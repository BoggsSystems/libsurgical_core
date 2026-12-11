use std::ffi::{CStr, CString};
use std::io::{self, Read, Write};
use std::net::{IpAddr, SocketAddr, TcpStream, ToSocketAddrs};
use std::os::raw::{c_char, c_int, c_void};
use std::os::unix::io::AsRawFd;
use std::ptr;
use std::time::Duration;

#[repr(C)]
struct SslCtxOpaque {
    _private: [u8; 0],
}

#[repr(C)]
struct SslOpaque {
    _private: [u8; 0],
}

extern "C" {
    fn sc_tls_ctx_new_client(
        ca_pem_path: *const c_char,
        ca_pem: *const c_char,
        ca_pem_len: usize,
        client_cert_path: *const c_char,
        client_cert_pem: *const c_char,
        client_cert_pem_len: usize,
        client_key_path: *const c_char,
        client_key_pem: *const c_char,
        client_key_pem_len: usize,
        verify_peer: c_int,
        err_buf: *mut c_char,
        err_cap: usize,
    ) -> *mut SslCtxOpaque;

    fn sc_tls_ctx_new_server(
        server_cert_pem: *const c_char,
        server_cert_len: usize,
        server_key_pem: *const c_char,
        server_key_len: usize,
        client_ca_pem: *const c_char,
        client_ca_len: usize,
        require_client_cert: c_int,
        max_tls_version_override: c_int,
        err_buf: *mut c_char,
        err_cap: usize,
    ) -> *mut SslCtxOpaque;

    fn sc_tls_ctx_free(ctx: *mut SslCtxOpaque);

    fn sc_tls_connect_fd(
        ctx: *mut SslCtxOpaque,
        fd: c_int,
        host: *const c_char,
        verify_hostname: c_int,
        is_ip: c_int,
        err_buf: *mut c_char,
        err_cap: usize,
    ) -> *mut SslOpaque;

    fn sc_tls_accept_fd(
        ctx: *mut SslCtxOpaque,
        fd: c_int,
        err_buf: *mut c_char,
        err_cap: usize,
    ) -> *mut SslOpaque;

    fn sc_tls_read(
        ssl: *mut SslOpaque,
        buf: *mut c_void,
        len: c_int,
        out_eof: *mut c_int,
        err_buf: *mut c_char,
        err_cap: usize,
    ) -> c_int;

    fn sc_tls_write(
        ssl: *mut SslOpaque,
        buf: *const c_void,
        len: c_int,
        err_buf: *mut c_char,
        err_cap: usize,
    ) -> c_int;

    fn sc_tls_shutdown_and_free(ssl: *mut SslOpaque);

    fn sc_tls_version_str(ssl: *mut SslOpaque) -> *const c_char;

    fn sc_tls_generate_self_signed_ca_and_leaf(
        cn: *const c_char,
        san_ext: *const c_char,
        is_client: c_int,
        ca_cert_in_pem: *const c_char,
        ca_key_in_pem: *const c_char,
        cert_out: *mut c_char,
        cert_cap: usize,
        cert_len: *mut usize,
        key_out: *mut c_char,
        key_cap: usize,
        key_len: *mut usize,
    ) -> c_int;
}

pub const TLS1_2_VERSION: i32 = 0x0303;
pub const TLS1_3_VERSION: i32 = 0x0304;

fn err_buf_to_string(buf: &[c_char]) -> String {
    unsafe {
        CStr::from_ptr(buf.as_ptr())
            .to_string_lossy()
            .into_owned()
    }
}

#[derive(Debug, Clone)]
pub struct TlsConfig {
    pub ca_pem_path: Option<String>,
    pub ca_pem_bytes: Option<Vec<u8>>,
    pub client_cert_pem_path: Option<String>,
    pub client_cert_pem_bytes: Option<Vec<u8>>,
    pub client_key_pem_path: Option<String>,
    pub client_key_pem_bytes: Option<Vec<u8>>,
    pub verify_peer: bool,
    pub verify_hostname: bool,
    pub connect_timeout: Duration,
    pub io_timeout: Duration,
}

impl Default for TlsConfig {
    fn default() -> Self {
        let connect_ms = std::env::var("SURGICAL_CLINICAL_CONNECT_TIMEOUT_MS")
            .ok()
            .and_then(|s| s.parse::<u64>().ok())
            .filter(|&v| v > 0)
            .unwrap_or(2000);
        let io_ms = std::env::var("SURGICAL_CLINICAL_IO_TIMEOUT_MS")
            .ok()
            .and_then(|s| s.parse::<u64>().ok())
            .filter(|&v| v > 0)
            .unwrap_or(5000);
        Self {
            ca_pem_path: std::env::var("SURGICAL_CLINICAL_CA_CERT").ok().filter(|s| !s.is_empty()),
            ca_pem_bytes: None,
            client_cert_pem_path: std::env::var("SURGICAL_CLINICAL_CLIENT_CERT").ok().filter(|s| !s.is_empty()),
            client_cert_pem_bytes: None,
            client_key_pem_path: std::env::var("SURGICAL_CLINICAL_CLIENT_KEY").ok().filter(|s| !s.is_empty()),
            client_key_pem_bytes: None,
            verify_peer: true,
            verify_hostname: true,
            connect_timeout: Duration::from_millis(connect_ms),
            io_timeout: Duration::from_millis(io_ms),
        }
    }
}

pub struct Tls13ClientContext {
    ctx: *mut SslCtxOpaque,
}

unsafe impl Send for Tls13ClientContext {}
unsafe impl Sync for Tls13ClientContext {}

impl Tls13ClientContext {
    pub fn new(config: &TlsConfig) -> Result<Self, String> {
        let ca_path_c = config
            .ca_pem_path
            .as_deref()
            .map(CString::new)
            .transpose()
            .map_err(|e| format!("Invalid CA path: {}", e))?;
        let cert_path_c = config
            .client_cert_pem_path
            .as_deref()
            .map(CString::new)
            .transpose()
            .map_err(|e| format!("Invalid client cert path: {}", e))?;
        let key_path_c = config
            .client_key_pem_path
            .as_deref()
            .map(CString::new)
            .transpose()
            .map_err(|e| format!("Invalid client key path: {}", e))?;

        let (ca_ptr, ca_len) = match &config.ca_pem_bytes {
            Some(b) if !b.is_empty() => (b.as_ptr() as *const c_char, b.len()),
            _ => (ptr::null(), 0),
        };
        let (cc_ptr, cc_len) = match &config.client_cert_pem_bytes {
            Some(b) if !b.is_empty() => (b.as_ptr() as *const c_char, b.len()),
            _ => (ptr::null(), 0),
        };
        let (ck_ptr, ck_len) = match &config.client_key_pem_bytes {
            Some(b) if !b.is_empty() => (b.as_ptr() as *const c_char, b.len()),
            _ => (ptr::null(), 0),
        };

        let mut err_buf = [0 as c_char; 512];
        let ctx = unsafe {
            sc_tls_ctx_new_client(
                ca_path_c.as_ref().map_or(ptr::null(), |s| s.as_ptr()),
                ca_ptr,
                ca_len,
                cert_path_c.as_ref().map_or(ptr::null(), |s| s.as_ptr()),
                cc_ptr,
                cc_len,
                key_path_c.as_ref().map_or(ptr::null(), |s| s.as_ptr()),
                ck_ptr,
                ck_len,
                if config.verify_peer { 1 } else { 0 },
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if ctx.is_null() {
            return Err(err_buf_to_string(&err_buf));
        }
        Ok(Self { ctx })
    }

    pub fn connect(&self, host: &str, port: u16, config: &TlsConfig) -> Result<Tls13Stream, String> {
        let addr_str = format!("{}:{}", host, port);
        let sock_addr: SocketAddr = addr_str
            .to_socket_addrs()
            .map_err(|e| format!("DNS resolution failed for {}: {}", addr_str, e))?
            .next()
            .ok_or_else(|| format!("No socket address resolved for {}", addr_str))?;

        let tcp = TcpStream::connect_timeout(&sock_addr, config.connect_timeout)
            .map_err(|e| format!("TCP connect to {} failed: {}", addr_str, e))?;
        tcp.set_read_timeout(Some(config.io_timeout)).ok();
        tcp.set_write_timeout(Some(config.io_timeout)).ok();
        tcp.set_nodelay(true).ok();

        let host_c = CString::new(host).map_err(|e| format!("Invalid host: {}", e))?;
        let is_ip = if host.parse::<IpAddr>().is_ok() { 1 } else { 0 };
        let mut err_buf = [0 as c_char; 512];
        let ssl = unsafe {
            sc_tls_connect_fd(
                self.ctx,
                tcp.as_raw_fd(),
                host_c.as_ptr(),
                if config.verify_hostname { 1 } else { 0 },
                is_ip,
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if ssl.is_null() {
            return Err(err_buf_to_string(&err_buf));
        }
        Ok(Tls13Stream { ssl, _tcp: tcp })
    }
}

impl Drop for Tls13ClientContext {
    fn drop(&mut self) {
        if !self.ctx.is_null() {
            unsafe { sc_tls_ctx_free(self.ctx) };
            self.ctx = ptr::null_mut();
        }
    }
}

pub struct Tls13Stream {
    ssl: *mut SslOpaque,
    _tcp: TcpStream,
}

unsafe impl Send for Tls13Stream {}

impl Tls13Stream {
    pub fn connect(host: &str, port: u16, config: &TlsConfig) -> Result<Self, String> {
        let ctx = Tls13ClientContext::new(config)?;
        ctx.connect(host, port, config)
    }

    pub fn negotiated_version(&self) -> String {
        unsafe {
            let p = sc_tls_version_str(self.ssl);
            if p.is_null() {
                "NONE".to_string()
            } else {
                CStr::from_ptr(p).to_string_lossy().into_owned()
            }
        }
    }
}

impl Read for Tls13Stream {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        let mut eof: c_int = 0;
        let mut err_buf = [0 as c_char; 512];
        let read_len = buf.len().min(c_int::MAX as usize) as c_int;
        let n = unsafe {
            sc_tls_read(
                self.ssl,
                buf.as_mut_ptr() as *mut c_void,
                read_len,
                &mut eof,
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if n > 0 {
            return Ok(n as usize);
        }
        if eof != 0 {
            return Ok(0);
        }
        Err(io::Error::new(
            io::ErrorKind::Other,
            err_buf_to_string(&err_buf),
        ))
    }
}

impl Write for Tls13Stream {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        let mut err_buf = [0 as c_char; 512];
        let write_len = buf.len().min(c_int::MAX as usize) as c_int;
        let n = unsafe {
            sc_tls_write(
                self.ssl,
                buf.as_ptr() as *const c_void,
                write_len,
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if n > 0 {
            return Ok(n as usize);
        }
        Err(io::Error::new(
            io::ErrorKind::Other,
            err_buf_to_string(&err_buf),
        ))
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Drop for Tls13Stream {
    fn drop(&mut self) {
        if !self.ssl.is_null() {
            unsafe { sc_tls_shutdown_and_free(self.ssl) };
            self.ssl = ptr::null_mut();
        }
    }
}

pub struct Tls13ServerContext {
    ctx: *mut SslCtxOpaque,
}

unsafe impl Send for Tls13ServerContext {}
unsafe impl Sync for Tls13ServerContext {}

impl Tls13ServerContext {
    pub fn new(
        server_cert_pem: &[u8],
        server_key_pem: &[u8],
        client_ca_pem: Option<&[u8]>,
    ) -> Result<Self, String> {
        Self::new_with_tls_version(server_cert_pem, server_key_pem, client_ca_pem, 0)
    }

    pub fn new_with_tls_version(
        server_cert_pem: &[u8],
        server_key_pem: &[u8],
        client_ca_pem: Option<&[u8]>,
        max_tls_version_override: i32,
    ) -> Result<Self, String> {
        let mut err_buf = [0 as c_char; 512];
        let (ca_ptr, ca_len, req_client) = match client_ca_pem {
            Some(ca) if !ca.is_empty() => (ca.as_ptr() as *const c_char, ca.len(), 1),
            _ => (ptr::null(), 0, 0),
        };
        let ctx = unsafe {
            sc_tls_ctx_new_server(
                server_cert_pem.as_ptr() as *const c_char,
                server_cert_pem.len(),
                server_key_pem.as_ptr() as *const c_char,
                server_key_pem.len(),
                ca_ptr,
                ca_len,
                req_client,
                max_tls_version_override,
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if ctx.is_null() {
            return Err(err_buf_to_string(&err_buf));
        }
        Ok(Self { ctx })
    }

    pub fn accept(&self, tcp: TcpStream) -> Result<Tls13Stream, String> {
        tcp.set_read_timeout(Some(Duration::from_millis(5000))).ok();
        tcp.set_write_timeout(Some(Duration::from_millis(5000))).ok();
        let mut err_buf = [0 as c_char; 512];
        let ssl = unsafe {
            sc_tls_accept_fd(
                self.ctx,
                tcp.as_raw_fd(),
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if ssl.is_null() {
            return Err(err_buf_to_string(&err_buf));
        }
        Ok(Tls13Stream { ssl, _tcp: tcp })
    }
}

impl Drop for Tls13ServerContext {
    fn drop(&mut self) {
        if !self.ctx.is_null() {
            unsafe { sc_tls_ctx_free(self.ctx) };
            self.ctx = ptr::null_mut();
        }
    }
}

#[derive(Debug, Clone)]
pub struct TestPkiBundle {
    pub ca_cert_pem: Vec<u8>,
    pub ca_key_pem: Vec<u8>,
    pub server_cert_pem: Vec<u8>,
    pub server_key_pem: Vec<u8>,
    pub client_cert_pem: Vec<u8>,
    pub client_key_pem: Vec<u8>,
}

impl TestPkiBundle {
    pub fn generate() -> Result<Self, String> {
        let (ca_cert_pem, ca_key_pem) = generate_cert("SurgicalCore-Test-CA", None, false, None)?;
        let (server_cert_pem, server_key_pem) = generate_cert(
            "127.0.0.1",
            Some("IP:127.0.0.1,DNS:localhost"),
            false,
            Some((&ca_cert_pem, &ca_key_pem)),
        )?;
        let (client_cert_pem, client_key_pem) = generate_cert(
            "surgicalcore-client",
            Some("DNS:surgicalcore-client"),
            true,
            Some((&ca_cert_pem, &ca_key_pem)),
        )?;
        Ok(Self {
            ca_cert_pem,
            ca_key_pem,
            server_cert_pem,
            server_key_pem,
            client_cert_pem,
            client_key_pem,
        })
    }
}

pub fn generate_cert(
    cn: &str,
    san: Option<&str>,
    is_client: bool,
    ca: Option<(&[u8], &[u8])>,
) -> Result<(Vec<u8>, Vec<u8>), String> {
    let cn_c = CString::new(cn).map_err(|e| e.to_string())?;
    let san_c = san.map(CString::new).transpose().map_err(|e| e.to_string())?;
    let ca_cert_c = ca
        .map(|(c, _)| CString::new(c.to_vec()))
        .transpose()
        .map_err(|e| e.to_string())?;
    let ca_key_c = ca
        .map(|(_, k)| CString::new(k.to_vec()))
        .transpose()
        .map_err(|e| e.to_string())?;

    let mut cert_buf = vec![0 as c_char; 8192];
    let mut key_buf = vec![0 as c_char; 8192];
    let mut cert_len: usize = 0;
    let mut key_len: usize = 0;

    let ok = unsafe {
        sc_tls_generate_self_signed_ca_and_leaf(
            cn_c.as_ptr(),
            san_c.as_ref().map_or(ptr::null(), |s| s.as_ptr()),
            if is_client { 1 } else { 0 },
            ca_cert_c.as_ref().map_or(ptr::null(), |s| s.as_ptr()),
            ca_key_c.as_ref().map_or(ptr::null(), |s| s.as_ptr()),
            cert_buf.as_mut_ptr(),
            cert_buf.len(),
            &mut cert_len,
            key_buf.as_mut_ptr(),
            key_buf.len(),
            &mut key_len,
        )
    };
    if ok != 1 {
        return Err("Failed to generate self-signed ECDSA P-256 certificate".to_string());
    }
    let cert_bytes: Vec<u8> = cert_buf[..cert_len].iter().map(|&c| c as u8).collect();
    let key_bytes: Vec<u8> = key_buf[..key_len].iter().map(|&c| c as u8).collect();
    Ok((cert_bytes, key_bytes))
}
