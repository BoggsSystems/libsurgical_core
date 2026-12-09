use crate::dicom::volumetric::{DicomPart10Reader, DicomPart10Volume};
use crate::dicom::worklist::DicomPatientRecord;
use crate::http::{http_request, EndpointScheme, JsonValue, ParsedUrl};
use crate::tls13::TlsConfig;
use std::time::{SystemTime, UNIX_EPOCH};

pub struct DicomWebClient {
    base_url: String,
    tls_config: TlsConfig,
    bearer_token: Option<String>,
}

impl DicomWebClient {
    pub fn new(base_url: &str) -> Self {
        Self {
            base_url: base_url.to_string(),
            tls_config: TlsConfig::default(),
            bearer_token: std::env::var("SURGICAL_CLINICAL_BEARER_TOKEN")
                .ok()
                .filter(|s| !s.is_empty()),
        }
    }

    pub fn with_tls_config(mut self, tls_config: TlsConfig) -> Self {
        self.tls_config = tls_config;
        self
    }

    pub fn with_bearer_token(mut self, token: Option<String>) -> Self {
        self.bearer_token = token;
        self
    }

    pub fn set_tls_config(&mut self, tls_config: TlsConfig) {
        self.tls_config = tls_config;
    }

    pub fn set_bearer_token(&mut self, token: Option<String>) {
        self.bearer_token = token;
    }

    pub fn is_mock(&self) -> bool {
        let trimmed = self.base_url.trim();
        trimmed.is_empty() || trimmed.starts_with("mock://")
    }

    pub fn qido_workitems(&self) -> Result<Vec<DicomPatientRecord>, String> {
        self.qido_get("/workitems")
    }

    pub fn qido_studies(&self) -> Result<Vec<DicomPatientRecord>, String> {
        self.qido_get("/studies")
    }

    fn qido_get(&self, resource_path: &str) -> Result<Vec<DicomPatientRecord>, String> {
        let parsed = ParsedUrl::parse(&self.base_url, 443, 8042)?;
        if parsed.scheme == EndpointScheme::Mock {
            return Ok(DicomPatientRecord::mock_cohort());
        }

        let path = parsed.join_path(resource_path);
        let auth_header;
        let mut headers: Vec<(&str, &str)> = vec![("Accept", "application/dicom+json")];
        if let Some(ref tok) = self.bearer_token {
            auth_header = format!("Bearer {}", tok);
            headers.push(("Authorization", &auth_header));
        }

        let resp = http_request(&parsed, "GET", &path, &headers, &[], &self.tls_config)?;
        if !resp.is_success() {
            return Err(format!(
                "QIDO-RS GET {} failed with HTTP {}: {}",
                path,
                resp.status_code,
                String::from_utf8_lossy(&resp.body)
            ));
        }

        let body_str = std::str::from_utf8(&resp.body)
            .map_err(|e| format!("QIDO-RS response is not valid UTF-8: {}", e))?;
        parse_qido_json_records(body_str)
    }

    pub fn wado_retrieve_instance(
        &self,
        study_uid: &str,
        series_uid: &str,
        sop_instance_uid: &str,
    ) -> Result<DicomPart10Volume, String> {
        let parsed = ParsedUrl::parse(&self.base_url, 443, 8042)?;
        if parsed.scheme == EndpointScheme::Mock {
            return Err("WADO-RS cannot retrieve binary instance from mock:// endpoint".to_string());
        }

        let rel = format!(
            "/studies/{}/series/{}/instances/{}",
            study_uid, series_uid, sop_instance_uid
        );
        let path = parsed.join_path(&rel);
        let auth_header;
        let mut headers: Vec<(&str, &str)> = vec![(
            "Accept",
            "multipart/related; type=\"application/dicom\"",
        )];
        if let Some(ref tok) = self.bearer_token {
            auth_header = format!("Bearer {}", tok);
            headers.push(("Authorization", &auth_header));
        }

        let resp = http_request(&parsed, "GET", &path, &headers, &[], &self.tls_config)?;
        if !resp.is_success() {
            return Err(format!(
                "WADO-RS GET {} failed with HTTP {}: {}",
                path,
                resp.status_code,
                String::from_utf8_lossy(&resp.body)
            ));
        }

        let content_type = resp.header("content-type").unwrap_or("");
        let dicom_bytes = if content_type.to_ascii_lowercase().contains("multipart/related") {
            let boundary = extract_multipart_boundary(content_type).ok_or_else(|| {
                format!(
                    "WADO-RS multipart/related missing boundary in Content-Type: '{}'",
                    content_type
                )
            })?;
            let parts = parse_multipart_related(&resp.body, &boundary)?;
            parts
                .into_iter()
                .find(|p| p.body.len() > 132 && &p.body[128..132] == b"DICM")
                .map(|p| p.body)
                .ok_or_else(|| "WADO-RS multipart response contained no valid DICOM Part 10 part".to_string())?
        } else {
            resp.body
        };

        DicomPart10Reader::read_bytes(&dicom_bytes)
    }

    pub fn stow_store_instance(
        &self,
        study_uid: Option<&str>,
        dicom_part10_bytes: &[u8],
    ) -> Result<String, String> {
        let parsed = ParsedUrl::parse(&self.base_url, 443, 8042)?;
        if parsed.scheme == EndpointScheme::Mock {
            return Ok("STOW_MOCK_ACCEPTED".to_string());
        }

        if dicom_part10_bytes.len() < 132 || &dicom_part10_bytes[128..132] != b"DICM" {
            return Err("STOW-RS payload is not valid DICOM Part 10".to_string());
        }

        let suffix = match study_uid {
            Some(uid) if !uid.trim().is_empty() => format!("/studies/{}", uid.trim()),
            _ => "/studies".to_string(),
        };
        let path = parsed.join_path(&suffix);

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let boundary = format!("----SurgicalCoreStowBoundary{:x}", nanos);
        let body = build_multipart_related(&boundary, "application/dicom", dicom_part10_bytes);
        let content_type = format!(
            "multipart/related; type=\"application/dicom\"; boundary={}",
            boundary
        );

        let auth_header;
        let mut headers: Vec<(&str, &str)> = vec![
            ("Content-Type", &content_type),
            ("Accept", "application/dicom+json"),
        ];
        if let Some(ref tok) = self.bearer_token {
            auth_header = format!("Bearer {}", tok);
            headers.push(("Authorization", &auth_header));
        }

        let resp = http_request(&parsed, "POST", &path, &headers, &body, &self.tls_config)?;
        if !resp.is_success() {
            return Err(format!(
                "STOW-RS POST {} failed with HTTP {}: {}",
                path,
                resp.status_code,
                String::from_utf8_lossy(&resp.body)
            ));
        }

        Ok(String::from_utf8_lossy(&resp.body).into_owned())
    }
}

pub struct MultipartPart {
    pub content_type: Option<String>,
    pub body: Vec<u8>,
}

pub fn build_multipart_related(boundary: &str, part_content_type: &str, part_body: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(part_body.len() + boundary.len() * 2 + 128);
    out.extend_from_slice(format!("--{}\r\n", boundary).as_bytes());
    out.extend_from_slice(format!("Content-Type: {}\r\n\r\n", part_content_type).as_bytes());
    out.extend_from_slice(part_body);
    out.extend_from_slice(format!("\r\n--{}--\r\n", boundary).as_bytes());
    out
}

pub fn extract_multipart_boundary(content_type: &str) -> Option<String> {
    for param in content_type.split(';') {
        let trimmed = param.trim();
        if trimmed.len() >= 9 && trimmed[..9].eq_ignore_ascii_case("boundary=") {
            let val = trimmed[9..].trim();
            let unquoted = val.trim_matches('"').trim_matches('\'');
            if !unquoted.is_empty() {
                return Some(unquoted.to_string());
            }
        }
    }
    None
}

pub fn parse_multipart_related(body: &[u8], boundary: &str) -> Result<Vec<MultipartPart>, String> {
    let marker = format!("--{}", boundary);
    let marker_bytes = marker.as_bytes();
    let mut positions = Vec::new();
    let mut i = 0usize;
    while i + marker_bytes.len() <= body.len() {
        if &body[i..i + marker_bytes.len()] == marker_bytes {
            positions.push(i);
            i += marker_bytes.len();
        } else {
            i += 1;
        }
    }
    if positions.len() < 2 {
        return Err("Multipart payload missing closing boundary".to_string());
    }

    let mut parts = Vec::new();
    for win in positions.windows(2) {
        let mut start = win[0] + marker_bytes.len();
        let end = win[1];
        if start >= end {
            continue;
        }
        if body.get(start..start + 2) == Some(b"--") {
            break;
        }
        if body.get(start..start + 2) == Some(b"\r\n") {
            start += 2;
        } else if body.get(start) == Some(&b'\n') {
            start += 1;
        }

        let slice = &body[start..end];
        let (hdr_end, sep_len) = if let Some(p) = slice.windows(4).position(|w| w == b"\r\n\r\n") {
            (p, 4)
        } else if let Some(p) = slice.windows(2).position(|w| w == b"\n\n") {
            (p, 2)
        } else {
            return Err("Multipart part missing header separator".to_string());
        };

        let hdr_str = String::from_utf8_lossy(&slice[..hdr_end]);
        let mut content_type = None;
        for line in hdr_str.lines() {
            if let Some((k, v)) = line.split_once(':') {
                if k.trim().eq_ignore_ascii_case("content-type") {
                    content_type = Some(v.trim().to_string());
                }
            }
        }

        let mut part_body = &slice[hdr_end + sep_len..];
        if part_body.ends_with(b"\r\n") {
            part_body = &part_body[..part_body.len() - 2];
        } else if part_body.ends_with(b"\n") {
            part_body = &part_body[..part_body.len() - 1];
        }

        parts.push(MultipartPart {
            content_type,
            body: part_body.to_vec(),
        });
    }

    if parts.is_empty() {
        return Err("No parts found in multipart/related response".to_string());
    }
    Ok(parts)
}

fn dicom_tag_first_str(obj: &JsonValue, tag: &str) -> Option<String> {
    let entry = obj.get(tag)?;
    let arr = entry.get("Value")?.as_array()?;
    let first = arr.first()?;
    if let Some(s) = first.as_str() {
        return Some(s.to_string());
    }
    if let Some(pn_obj) = first.as_object() {
        if let Some(alpha) = pn_obj.get("Alphabetic").and_then(|v| v.as_str()) {
            return Some(alpha.replace('^', " ").trim().to_string());
        }
    }
    None
}

fn normalize_dicom_date(raw: &str) -> String {
    let trimmed = raw.trim();
    if trimmed.len() == 8 && trimmed.bytes().all(|b| b.is_ascii_digit()) {
        format!("{}-{}-{}", &trimmed[0..4], &trimmed[4..6], &trimmed[6..8])
    } else {
        trimmed.to_string()
    }
}

pub fn parse_qido_json_records(json_str: &str) -> Result<Vec<DicomPatientRecord>, String> {
    let root = JsonValue::parse(json_str)?;
    let items = root
        .as_array()
        .ok_or_else(|| "QIDO-RS response root must be a JSON array".to_string())?;

    let mut records = Vec::with_capacity(items.len());
    for item in items {
        let patient_id = dicom_tag_first_str(item, "00100020")
            .or_else(|| item.get("patient_id").and_then(|v| v.as_str()).map(String::from))
            .unwrap_or_else(|| "UNKNOWN".to_string());
        let full_name = dicom_tag_first_str(item, "00100010")
            .or_else(|| item.get("full_name").and_then(|v| v.as_str()).map(String::from))
            .unwrap_or_else(|| format!("Patient {}", patient_id));
        let birth_date = dicom_tag_first_str(item, "00100030")
            .map(|d| normalize_dicom_date(&d))
            .or_else(|| item.get("birth_date").and_then(|v| v.as_str()).map(String::from))
            .unwrap_or_else(|| "1970-01-01".to_string());
        let gender = dicom_tag_first_str(item, "00100040")
            .or_else(|| item.get("gender").and_then(|v| v.as_str()).map(String::from))
            .unwrap_or_else(|| "U".to_string());
        let accession_number = dicom_tag_first_str(item, "00080050")
            .or_else(|| item.get("accession_number").and_then(|v| v.as_str()).map(String::from))
            .unwrap_or_else(|| format!("ACC_{}", patient_id));

        let sps_desc = item
            .get("00400100")
            .and_then(|v| v.get("Value"))
            .and_then(|v| v.as_array())
            .and_then(|arr| arr.first())
            .and_then(|sps| dicom_tag_first_str(sps, "00400007"));

        let anatomical_location = dicom_tag_first_str(item, "00400007")
            .or(sps_desc)
            .or_else(|| dicom_tag_first_str(item, "00081030"))
            .or_else(|| dicom_tag_first_str(item, "00321060"))
            .or_else(|| item.get("anatomical_location").and_then(|v| v.as_str()).map(String::from))
            .unwrap_or_else(|| "Target Resection Site".to_string());

        let presumptive_diagnosis = dicom_tag_first_str(item, "00081080")
            .or_else(|| dicom_tag_first_str(item, "00321064"))
            .or_else(|| dicom_tag_first_str(item, "00401002"))
            .or_else(|| item.get("presumptive_diagnosis").and_then(|v| v.as_str()).map(String::from))
            .unwrap_or_else(|| "Surgical Oncology Assessment".to_string());

        let scheduled_stage = dicom_tag_first_str(item, "00091001")
            .and_then(|s| s.trim().parse::<u32>().ok())
            .or_else(|| item.get("scheduled_stage").and_then(|v| v.as_u64()).map(|n| n as u32))
            .unwrap_or(1);

        records.push(DicomPatientRecord {
            patient_id,
            full_name,
            birth_date,
            gender,
            accession_number,
            anatomical_location,
            presumptive_diagnosis,
            scheduled_stage,
        });
    }
    Ok(records)
}
