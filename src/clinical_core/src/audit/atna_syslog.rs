use crate::tls13::{Tls13Stream, TlsConfig};
use std::io::Write;
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AtnaEventOutcome {
    Success = 0,
    MinorFailure = 4,
    SeriousFailure = 8,
    MajorFailure = 12,
}

#[derive(Debug, Clone)]
pub struct AtnaAuditEvent {
    pub event_id_code: String,
    pub event_id_display: String,
    pub action_code: char, // 'C' = Create, 'R' = Read, 'U' = Update, 'D' = Delete, 'E' = Execute
    pub outcome: AtnaEventOutcome,
    pub actor_user_id: String,
    pub source_device_id: String,
    pub patient_id: Option<String>,
    pub study_uid: Option<String>,
}

impl AtnaAuditEvent {
    pub fn dicom_instances_transferred(
        actor_user_id: &str,
        source_device_id: &str,
        patient_id: &str,
        study_uid: &str,
        outcome: AtnaEventOutcome,
    ) -> Self {
        Self {
            event_id_code: "110104".to_string(),
            event_id_display: "DICOM Instances Transferred".to_string(),
            action_code: 'C',
            outcome,
            actor_user_id: actor_user_id.to_string(),
            source_device_id: source_device_id.to_string(),
            patient_id: Some(patient_id.to_string()),
            study_uid: Some(study_uid.to_string()),
        }
    }

    pub fn to_rfc3881_xml(&self, timestamp_iso: &str) -> String {
        let mut xml = String::with_capacity(768);
        xml.push_str("<AuditMessage>");
        xml.push_str(&format!(
            "<EventIdentification EventActionCode=\"{}\" EventDateTime=\"{}\" EventOutcomeIndicator=\"{}\">",
            self.action_code,
            xml_escape(timestamp_iso),
            self.outcome as u8
        ));
        xml.push_str(&format!(
            "<EventID csd-code=\"{}\" codeSystemName=\"DCM\" originalText=\"{}\"/>",
            xml_escape(&self.event_id_code),
            xml_escape(&self.event_id_display)
        ));
        xml.push_str("</EventIdentification>");
        xml.push_str(&format!(
            "<ActiveParticipant UserID=\"{}\" UserIsRequestor=\"true\"/>",
            xml_escape(&self.actor_user_id)
        ));
        xml.push_str(&format!(
            "<AuditSourceIdentification AuditSourceID=\"{}\"/>",
            xml_escape(&self.source_device_id)
        ));
        if let Some(ref pid) = self.patient_id {
            xml.push_str(&format!(
                "<ParticipantObjectIdentification ParticipantObjectID=\"{}\" ParticipantObjectTypeCode=\"1\" ParticipantObjectTypeCodeRole=\"1\"><ParticipantObjectIDTypeCode csd-code=\"2\" codeSystemName=\"RFC-3881\" originalText=\"Patient Number\"/></ParticipantObjectIdentification>",
                xml_escape(pid)
            ));
        }
        if let Some(ref uid) = self.study_uid {
            xml.push_str(&format!(
                "<ParticipantObjectIdentification ParticipantObjectID=\"{}\" ParticipantObjectTypeCode=\"2\" ParticipantObjectTypeCodeRole=\"3\"><ParticipantObjectIDTypeCode csd-code=\"110180\" codeSystemName=\"DCM\" originalText=\"Study Instance UID\"/></ParticipantObjectIdentification>",
                xml_escape(uid)
            ));
        }
        xml.push_str("</AuditMessage>");
        xml
    }
}

pub struct AtnaSyslogClient {
    host: String,
    port: u16,
    hostname: String,
    app_name: String,
    facility_severity_pri: u8,
    tls_config: TlsConfig,
}

impl AtnaSyslogClient {
    pub fn new(host: &str, port: u16, tls_config: TlsConfig) -> Self {
        Self {
            host: host.to_string(),
            port,
            hostname: "surgicalcore-sc200".to_string(),
            app_name: "SurgicalCore".to_string(),
            facility_severity_pri: 85, // Security/Authpriv (10) * 8 + Notice (5)
            tls_config,
        }
    }

    pub fn with_identity(mut self, hostname: &str, app_name: &str) -> Self {
        self.hostname = hostname.to_string();
        self.app_name = app_name.to_string();
        self
    }

    /// Formats an RFC 5424 syslog record with UTF-8 BOM + IHE RFC-3881 XML AuditMessage
    /// and RFC 5425 octet-counted framing: `<LEN> <PRI>1 ... IHE+RFC-3881 - \xEF\xBB\xBF<AuditMessage.../>`.
    pub fn format_rfc5425_frame(&self, event: &AtnaAuditEvent) -> Vec<u8> {
        let ts = current_utc_rfc5424_timestamp();
        let pid = std::process::id();
        let xml = event.to_rfc3881_xml(&ts);

        let header = format!(
            "<{}>1 {} {} {} {} IHE+RFC-3881 - ",
            self.facility_severity_pri, ts, self.hostname, self.app_name, pid
        );

        let mut payload = Vec::with_capacity(header.len() + 3 + xml.len());
        payload.extend_from_slice(header.as_bytes());
        payload.extend_from_slice(&[0xEF, 0xBB, 0xBF]); // UTF-8 BOM
        payload.extend_from_slice(xml.as_bytes());

        let prefix = format!("{} ", payload.len());
        let mut frame = Vec::with_capacity(prefix.len() + payload.len());
        frame.extend_from_slice(prefix.as_bytes());
        frame.extend_from_slice(&payload);
        frame
    }

    pub fn send_event(&self, event: &AtnaAuditEvent) -> Result<(), String> {
        let frame = self.format_rfc5425_frame(event);
        let mut stream = Tls13Stream::connect(&self.host, self.port, &self.tls_config)?;
        stream
            .write_all(&frame)
            .map_err(|e| format!("ATNA Syslog TLS write failed: {}", e))?;
        stream
            .flush()
            .map_err(|e| format!("ATNA Syslog TLS flush failed: {}", e))?;
        Ok(())
    }
}

fn xml_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

pub fn current_utc_rfc5424_timestamp() -> String {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    let total_secs = dur.as_secs();
    let millis = dur.subsec_millis();

    let days = (total_secs / 86400) as i64;
    let rem = total_secs % 86400;
    let hour = rem / 3600;
    let minute = (rem % 3600) / 60;
    let second = rem % 60;

    // Howard Hinnant civil-from-days algorithm
    let z = days + 719468;
    let era = if z >= 0 { z } else { z - 146096 } / 146097;
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = mp + if mp < 10 { 3 } else { -9 };
    let year = y + if m <= 2 { 1 } else { 0 };

    format!(
        "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}.{:03}Z",
        year, m, d, hour, minute, second, millis
    )
}
