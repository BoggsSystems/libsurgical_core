use crate::tls13::{Tls13Stream, TlsConfig};
use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EndpointScheme {
    Https,
    Http,
    Mock,
}

#[derive(Debug, Clone)]
pub struct ParsedUrl {
    pub scheme: EndpointScheme,
    pub host: String,
    pub port: u16,
    pub base_path: String,
}

impl ParsedUrl {
    pub fn parse(raw: &str, default_https_port: u16, default_http_port: u16) -> Result<Self, String> {
        let trimmed = raw.trim();
        if trimmed.is_empty() || trimmed.starts_with("mock://") {
            return Ok(Self {
                scheme: EndpointScheme::Mock,
                host: "mock".to_string(),
                port: 0,
                base_path: String::new(),
            });
        }

        let (scheme, rest, default_port) = if let Some(r) = trimmed.strip_prefix("https://") {
            (EndpointScheme::Https, r, default_https_port)
        } else if let Some(r) = trimmed.strip_prefix("http://") {
            (EndpointScheme::Http, r, default_http_port)
        } else {
            return Err(format!("Unsupported URL scheme in '{}'", raw));
        };

        let (authority, path) = match rest.find('/') {
            Some(idx) => (&rest[..idx], &rest[idx..]),
            None => (rest, ""),
        };

        let (host, port) = if let Some(colon) = authority.rfind(':') {
            let h = &authority[..colon];
            let p_str = &authority[colon + 1..];
            let p = p_str
                .parse::<u16>()
                .map_err(|_| format!("Invalid port '{}' in URL '{}'", p_str, raw))?;
            (h, p)
        } else {
            (authority, default_port)
        };

        if host.is_empty() {
            return Err(format!("Empty host in URL '{}'", raw));
        }

        let clean_base = path.trim_end_matches('/').to_string();
        Ok(Self {
            scheme,
            host: host.to_string(),
            port,
            base_path: clean_base,
        })
    }

    pub fn join_path(&self, suffix: &str) -> String {
        let suffix_clean = if suffix.starts_with('/') {
            suffix.to_string()
        } else {
            format!("/{}", suffix)
        };
        if self.base_path.is_empty() {
            suffix_clean
        } else {
            format!("{}{}", self.base_path, suffix_clean)
        }
    }
}

#[derive(Debug, Clone)]
pub struct HttpResponse {
    pub status_code: u16,
    pub status_line: String,
    pub headers: BTreeMap<String, String>,
    pub body: Vec<u8>,
}

impl HttpResponse {
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers.get(&name.to_ascii_lowercase()).map(|s| s.as_str())
    }

    pub fn is_success(&self) -> bool {
        (200..=299).contains(&self.status_code)
    }
}

pub fn http_request(
    url: &ParsedUrl,
    method: &str,
    path_and_query: &str,
    extra_headers: &[(&str, &str)],
    body: &[u8],
    tls_config: &TlsConfig,
) -> Result<HttpResponse, String> {
    match url.scheme {
        EndpointScheme::Mock => Err("http_request called on mock:// endpoint".to_string()),
        EndpointScheme::Https => {
            let mut stream = Tls13Stream::connect(&url.host, url.port, tls_config)?;
            execute_http11(&mut stream, &url.host, url.port, method, path_and_query, extra_headers, body)
        }
        EndpointScheme::Http => {
            let addr_str = format!("{}:{}", url.host, url.port);
            let sock_addr: SocketAddr = addr_str
                .to_socket_addrs()
                .map_err(|e| format!("DNS resolution failed for {}: {}", addr_str, e))?
                .next()
                .ok_or_else(|| format!("No socket address resolved for {}", addr_str))?;
            let mut stream = TcpStream::connect_timeout(&sock_addr, tls_config.connect_timeout)
                .map_err(|e| format!("TCP connect to {} failed: {}", addr_str, e))?;
            stream.set_read_timeout(Some(tls_config.io_timeout)).ok();
            stream.set_write_timeout(Some(tls_config.io_timeout)).ok();
            execute_http11(&mut stream, &url.host, url.port, method, path_and_query, extra_headers, body)
        }
    }
}

fn execute_http11<S: Read + Write>(
    stream: &mut S,
    host: &str,
    port: u16,
    method: &str,
    path_and_query: &str,
    extra_headers: &[(&str, &str)],
    body: &[u8],
) -> Result<HttpResponse, String> {
    let mut req = Vec::with_capacity(512 + body.len());
    req.extend_from_slice(format!("{} {} HTTP/1.1\r\n", method, path_and_query).as_bytes());
    req.extend_from_slice(format!("Host: {}:{}\r\n", host, port).as_bytes());
    for (k, v) in extra_headers {
        req.extend_from_slice(format!("{}: {}\r\n", k, v).as_bytes());
    }
    if !body.is_empty() || method.eq_ignore_ascii_case("POST") || method.eq_ignore_ascii_case("PUT") {
        req.extend_from_slice(format!("Content-Length: {}\r\n", body.len()).as_bytes());
    }
    req.extend_from_slice(b"Connection: close\r\n\r\n");
    if !body.is_empty() {
        req.extend_from_slice(body);
    }

    stream
        .write_all(&req)
        .map_err(|e| format!("HTTP write failed: {}", e))?;
    stream
        .flush()
        .map_err(|e| format!("HTTP flush failed: {}", e))?;

    read_http11_response(stream)
}

fn find_header_end(buf: &[u8]) -> Option<usize> {
    buf.windows(4).position(|w| w == b"\r\n\r\n")
}

fn read_http11_response<S: Read>(stream: &mut S) -> Result<HttpResponse, String> {
    let mut raw = Vec::with_capacity(4096);
    let mut chunk = [0u8; 4096];
    let header_end = loop {
        if let Some(pos) = find_header_end(&raw) {
            break pos;
        }
        let n = stream
            .read(&mut chunk)
            .map_err(|e| format!("HTTP header read failed: {}", e))?;
        if n == 0 {
            return Err("Connection closed before HTTP response headers completed".to_string());
        }
        raw.extend_from_slice(&chunk[..n]);
        if raw.len() > 64 * 1024 {
            return Err("HTTP response headers exceeded 64 KiB".to_string());
        }
    };

    let header_bytes = &raw[..header_end];
    let mut body_buf = raw[header_end + 4..].to_vec();

    let header_str = String::from_utf8_lossy(header_bytes);
    let mut lines = header_str.split("\r\n");
    let status_line = lines
        .next()
        .ok_or_else(|| "Empty HTTP status line".to_string())?
        .to_string();
    let mut status_parts = status_line.split_whitespace();
    let _proto = status_parts.next().unwrap_or("");
    let status_code = status_parts
        .next()
        .and_then(|s| s.parse::<u16>().ok())
        .ok_or_else(|| format!("Malformed HTTP status line: {}", status_line))?;

    let mut headers = BTreeMap::new();
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
        }
    }

    let is_chunked = headers
        .get("transfer-encoding")
        .map(|v| v.to_ascii_lowercase().contains("chunked"))
        .unwrap_or(false);

    let body = if is_chunked {
        while let Ok(n) = stream.read(&mut chunk) {
            if n == 0 {
                break;
            }
            body_buf.extend_from_slice(&chunk[..n]);
        }
        decode_chunked_body(&body_buf)?
    } else if let Some(cl_str) = headers.get("content-length") {
        let content_len = cl_str
            .parse::<usize>()
            .map_err(|_| format!("Invalid Content-Length: {}", cl_str))?;
        while body_buf.len() < content_len {
            let n = stream
                .read(&mut chunk)
                .map_err(|e| format!("HTTP body read failed: {}", e))?;
            if n == 0 {
                return Err(format!(
                    "Truncated HTTP body: expected {} bytes, got {}",
                    content_len,
                    body_buf.len()
                ));
            }
            body_buf.extend_from_slice(&chunk[..n]);
        }
        body_buf.truncate(content_len);
        body_buf
    } else {
        while let Ok(n) = stream.read(&mut chunk) {
            if n == 0 {
                break;
            }
            body_buf.extend_from_slice(&chunk[..n]);
        }
        body_buf
    };

    Ok(HttpResponse {
        status_code,
        status_line,
        headers,
        body,
    })
}

fn decode_chunked_body(raw: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    loop {
        let rel_crlf = raw[pos..]
            .windows(2)
            .position(|w| w == b"\r\n")
            .ok_or_else(|| "Malformed chunked encoding: missing size CRLF".to_string())?;
        let size_line = String::from_utf8_lossy(&raw[pos..pos + rel_crlf]);
        let hex_part = size_line.split(';').next().unwrap_or("").trim();
        let chunk_len = usize::from_str_radix(hex_part, 16)
            .map_err(|_| format!("Invalid chunk hex size '{}'", hex_part))?;
        pos += rel_crlf + 2;
        if chunk_len == 0 {
            break;
        }
        if pos + chunk_len > raw.len() {
            return Err("Truncated chunked payload".to_string());
        }
        out.extend_from_slice(&raw[pos..pos + chunk_len]);
        pos += chunk_len;
        if raw.get(pos..pos + 2) != Some(b"\r\n") {
            return Err("Missing CRLF after chunk payload".to_string());
        }
        pos += 2;
    }
    Ok(out)
}

// =============================================================================
// Minimal Zero-Dependency JSON Parser (for QIDO-RS & FHIR R4 responses)
// =============================================================================

#[derive(Debug, Clone, PartialEq)]
pub enum JsonValue {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonValue>),
    Object(BTreeMap<String, JsonValue>),
}

impl JsonValue {
    pub fn parse(input: &str) -> Result<Self, String> {
        let bytes = input.as_bytes();
        let mut p = JsonParser { bytes, pos: 0 };
        let val = p.parse_value()?;
        p.skip_ws();
        if p.pos != p.bytes.len() {
            return Err(format!("Trailing JSON characters at byte {}", p.pos));
        }
        Ok(val)
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            JsonValue::String(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_u64(&self) -> Option<u64> {
        match self {
            JsonValue::Number(n) if *n >= 0.0 => Some(*n as u64),
            JsonValue::String(s) => s.trim().parse::<u64>().ok(),
            _ => None,
        }
    }

    pub fn as_array(&self) -> Option<&[JsonValue]> {
        match self {
            JsonValue::Array(a) => Some(a.as_slice()),
            _ => None,
        }
    }

    pub fn as_object(&self) -> Option<&BTreeMap<String, JsonValue>> {
        match self {
            JsonValue::Object(o) => Some(o),
            _ => None,
        }
    }

    pub fn get(&self, key: &str) -> Option<&JsonValue> {
        self.as_object()?.get(key)
    }
}

struct JsonParser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> JsonParser<'a> {
    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn parse_value(&mut self) -> Result<JsonValue, String> {
        self.skip_ws();
        match self.peek() {
            Some(b'{') => self.parse_object(),
            Some(b'[') => self.parse_array(),
            Some(b'"') => self.parse_string().map(JsonValue::String),
            Some(b't') => self.expect_bytes(b"true", JsonValue::Bool(true)),
            Some(b'f') => self.expect_bytes(b"false", JsonValue::Bool(false)),
            Some(b'n') => self.expect_bytes(b"null", JsonValue::Null),
            Some(c) if c == b'-' || c.is_ascii_digit() => self.parse_number(),
            Some(c) => Err(format!("Unexpected JSON char '{}' at {}", c as char, self.pos)),
            None => Err("Unexpected end of JSON input".to_string()),
        }
    }

    fn expect_bytes(&mut self, lit: &[u8], val: JsonValue) -> Result<JsonValue, String> {
        if self.bytes.get(self.pos..self.pos + lit.len()) == Some(lit) {
            self.pos += lit.len();
            Ok(val)
        } else {
            Err(format!("Invalid JSON literal at {}", self.pos))
        }
    }

    fn parse_object(&mut self) -> Result<JsonValue, String> {
        self.pos += 1; // '{'
        let mut map = BTreeMap::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(JsonValue::Object(map));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some(b'"') {
                return Err(format!("Expected JSON object key string at {}", self.pos));
            }
            let key = self.parse_string()?;
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(format!("Expected ':' after JSON key at {}", self.pos));
            }
            self.pos += 1;
            let val = self.parse_value()?;
            map.insert(key, val);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(JsonValue::Object(map));
                }
                _ => return Err(format!("Expected ',' or '}}' in JSON object at {}", self.pos)),
            }
        }
    }

    fn parse_array(&mut self) -> Result<JsonValue, String> {
        self.pos += 1; // '['
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(JsonValue::Array(items));
        }
        loop {
            items.push(self.parse_value()?);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b']') => {
                    self.pos += 1;
                    return Ok(JsonValue::Array(items));
                }
                _ => return Err(format!("Expected ',' or ']' in JSON array at {}", self.pos)),
            }
        }
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.pos += 1; // '"'
        let mut out = String::new();
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            if b == b'"' {
                self.pos += 1;
                return Ok(out);
            }
            if b == b'\\' {
                self.pos += 1;
                if self.pos >= self.bytes.len() {
                    return Err("Unterminated JSON escape".to_string());
                }
                match self.bytes[self.pos] {
                    b'"' => out.push('"'),
                    b'\\' => out.push('\\'),
                    b'/' => out.push('/'),
                    b'b' => out.push('\x08'),
                    b'f' => out.push('\x0c'),
                    b'n' => out.push('\n'),
                    b'r' => out.push('\r'),
                    b't' => out.push('\t'),
                    b'u' => {
                        if self.pos + 4 >= self.bytes.len() {
                            return Err("Truncated \\uXXXX escape".to_string());
                        }
                        let hex = std::str::from_utf8(&self.bytes[self.pos + 1..self.pos + 5])
                            .map_err(|_| "Invalid UTF-8 in \\uXXXX".to_string())?;
                        let code = u32::from_str_radix(hex, 16)
                            .map_err(|_| "Invalid hex in \\uXXXX".to_string())?;
                        if let Some(ch) = char::from_u32(code) {
                            out.push(ch);
                        }
                        self.pos += 4;
                    }
                    other => return Err(format!("Invalid JSON escape \\{}", other as char)),
                }
                self.pos += 1;
            } else {
                let start = self.pos;
                while self.pos < self.bytes.len()
                    && self.bytes[self.pos] != b'"'
                    && self.bytes[self.pos] != b'\\'
                {
                    self.pos += 1;
                }
                let segment = std::str::from_utf8(&self.bytes[start..self.pos])
                    .map_err(|_| "Invalid UTF-8 in JSON string".to_string())?;
                out.push_str(segment);
            }
        }
        Err("Unterminated JSON string".to_string())
    }

    fn parse_number(&mut self) -> Result<JsonValue, String> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        while self.pos < self.bytes.len()
            && (self.bytes[self.pos].is_ascii_digit()
                || matches!(self.bytes[self.pos], b'.' | b'e' | b'E' | b'+' | b'-'))
        {
            self.pos += 1;
        }
        let s = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| "Invalid UTF-8 in JSON number".to_string())?;
        let n = s
            .parse::<f64>()
            .map_err(|_| format!("Invalid JSON number '{}'", s))?;
        Ok(JsonValue::Number(n))
    }
}

pub fn json_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len() + 8);
    for ch in input.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out
}
