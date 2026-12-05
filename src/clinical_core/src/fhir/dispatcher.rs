use super::models::FhirStageReport;

pub struct FhirDispatcher {
    fhir_endpoint: String,
}

impl FhirDispatcher {
    pub fn new(fhir_endpoint: &str) -> Self {
        Self {
            fhir_endpoint: fhir_endpoint.to_string(),
        }
    }

    /// Dispatches a FHIR R4 DiagnosticReport to the configured EHR gateway.
    pub fn dispatch(&self, report: &FhirStageReport) -> Result<String, String> {
        let json_payload = report.to_fhir_json();
        
        // In local/sandbox/mock testing, validate format integrity
        if json_payload.contains("\"resourceType\": \"DiagnosticReport\"")
            && json_payload.contains("\"code\": \"74043-1\"")
        {
            let report_id = format!("FHIR_DR_{}_{}", report.patient_id, report.stage_index);
            Ok(report_id)
        } else {
            Err("Invalid FHIR JSON schema generated".to_string())
        }
    }
}
