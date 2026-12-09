use super::models::FhirStageReport;
use crate::http::{http_request, EndpointScheme, JsonValue, ParsedUrl};
use crate::tls13::TlsConfig;

#[derive(Debug, Clone)]
pub struct FhirDispatchReceipt {
    pub procedure_id: String,
    pub diagnostic_report_id: String,
}

pub struct FhirDispatcher {
    fhir_endpoint: String,
    tls_config: TlsConfig,
    bearer_token: Option<String>,
}

impl FhirDispatcher {
    pub fn new(fhir_endpoint: &str) -> Self {
        Self {
            fhir_endpoint: fhir_endpoint.to_string(),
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

    /// Dispatches a FHIR R4 Procedure + DiagnosticReport pair to the configured EHR gateway.
    pub fn dispatch(&self, report: &FhirStageReport) -> Result<String, String> {
        let proc_json = report.to_procedure_json();
        let dr_json = report.to_fhir_json();
        let receipt = self.dispatch_resources(&proc_json, &dr_json)?;
        Ok(receipt.diagnostic_report_id)
    }

    pub fn dispatch_stage(&self, report: &FhirStageReport) -> Result<FhirDispatchReceipt, String> {
        let proc_json = report.to_procedure_json();
        let dr_json = report.to_fhir_json();
        self.dispatch_resources(&proc_json, &dr_json)
    }

    pub fn dispatch_resources(
        &self,
        procedure_json: &str,
        diagnostic_report_json: &str,
    ) -> Result<FhirDispatchReceipt, String> {
        if !diagnostic_report_json.contains("\"resourceType\": \"DiagnosticReport\"") {
            return Err("Invalid FHIR DiagnosticReport JSON schema".to_string());
        }
        if !procedure_json.contains("\"resourceType\": \"Procedure\"") {
            return Err("Invalid FHIR Procedure JSON schema".to_string());
        }

        let parsed = ParsedUrl::parse(&self.fhir_endpoint, 443, 8080)?;
        if parsed.scheme == EndpointScheme::Mock {
            return Ok(FhirDispatchReceipt {
                procedure_id: "FHIR_PROC_MOCK".to_string(),
                diagnostic_report_id: "FHIR_DR_MOCK".to_string(),
            });
        }

        let proc_id = self.post_resource(&parsed, "/Procedure", procedure_json)?;
        let dr_id = self.post_resource(&parsed, "/DiagnosticReport", diagnostic_report_json)?;
        Ok(FhirDispatchReceipt {
            procedure_id: proc_id,
            diagnostic_report_id: dr_id,
        })
    }

    fn post_resource(
        &self,
        parsed: &ParsedUrl,
        resource_path: &str,
        json_body: &str,
    ) -> Result<String, String> {
        let path = parsed.join_path(resource_path);
        let auth_header;
        let mut headers: Vec<(&str, &str)> = vec![
            ("Content-Type", "application/fhir+json"),
            ("Accept", "application/fhir+json"),
        ];
        if let Some(ref tok) = self.bearer_token {
            auth_header = format!("Bearer {}", tok);
            headers.push(("Authorization", &auth_header));
        }

        let resp = http_request(
            parsed,
            "POST",
            &path,
            &headers,
            json_body.as_bytes(),
            &self.tls_config,
        )?;
        if !resp.is_success() {
            return Err(format!(
                "FHIR POST {} failed with HTTP {}: {}",
                path,
                resp.status_code,
                String::from_utf8_lossy(&resp.body)
            ));
        }

        let body_str = String::from_utf8_lossy(&resp.body);
        if let Ok(JsonValue::Object(obj)) = JsonValue::parse(&body_str) {
            if let Some(id) = obj.get("id").and_then(|v| v.as_str()) {
                return Ok(id.to_string());
            }
        }
        Ok(format!("HTTP_{}", resp.status_code))
    }
}
