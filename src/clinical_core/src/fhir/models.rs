use crate::http::json_escape;

pub const DEFAULT_REPORT_LOINC_CODE: &str = "11526-1";
pub const DEFAULT_PROCEDURE_SNOMED_CODE: &str = "387713003";

#[derive(Debug, Clone)]
pub struct FhirStageReport {
    pub patient_id: String,
    pub surgeon_id: String,
    pub stage_index: u32,
    pub margin_clearance_percent: f32,
    pub laser_energy_joules: f32,
    pub ablation_depth_mm: f32,
    pub timestamp_utc: String,
    pub procedure_snomed_code: Option<String>,
    pub report_loinc_code: Option<String>,
}

impl FhirStageReport {
    pub fn effective_loinc_code(&self) -> &str {
        match self.report_loinc_code.as_deref() {
            Some(code) if !code.trim().is_empty() => code,
            _ => DEFAULT_REPORT_LOINC_CODE,
        }
    }

    pub fn effective_snomed_code(&self) -> &str {
        match self.procedure_snomed_code.as_deref() {
            Some(code) if !code.trim().is_empty() => code,
            _ => DEFAULT_PROCEDURE_SNOMED_CODE,
        }
    }

    /// Serializes a standalone HL7 FHIR R4 Procedure resource in JSON format.
    pub fn to_procedure_json(&self) -> String {
        let snomed_code = json_escape(self.effective_snomed_code());
        let patient_id = json_escape(&self.patient_id);
        let surgeon_id = json_escape(&self.surgeon_id);
        let ts = json_escape(&self.timestamp_utc);

        let mut s = String::with_capacity(1024);
        s.push_str("{\n");
        s.push_str("  \"resourceType\": \"Procedure\",\n");
        s.push_str(&format!("  \"id\": \"ablation-procedure-{}\",\n", self.stage_index));
        s.push_str("  \"status\": \"completed\",\n");
        s.push_str("  \"code\": {\n");
        s.push_str("    \"coding\": [{\n");
        s.push_str("      \"system\": \"http://snomed.info/sct\",\n");
        s.push_str(&format!("      \"code\": \"{}\",\n", snomed_code));
        s.push_str("      \"display\": \"Surgical resection procedure\"\n");
        s.push_str("    }],\n");
        s.push_str("    \"text\": \"SurgicalCore Image-Guided Resection Stage\"\n");
        s.push_str("  },\n");
        s.push_str(&format!("  \"subject\": {{ \"identifier\": {{ \"system\": \"urn:surgicalcore:mrn\", \"value\": \"{}\" }}, \"display\": \"Patient {}\" }},\n", patient_id, patient_id));
        s.push_str(&format!("  \"performedDateTime\": \"{}\",\n", ts));
        s.push_str("  \"performer\": [{\n");
        s.push_str(&format!("    \"actor\": {{ \"identifier\": {{ \"system\": \"urn:surgicalcore:practitioner\", \"value\": \"{}\" }}, \"display\": \"Attending Surgeon {}\" }}\n", surgeon_id, surgeon_id));
        s.push_str("  }],\n");
        s.push_str(&format!(
            "  \"note\": [{{ \"text\": \"Stage {}, Margin Clearance: {:.2}%, Laser Energy: {:.2} J, Ablation Depth: {:.3} mm\" }}]\n",
            self.stage_index,
            self.margin_clearance_percent,
            self.laser_energy_joules,
            self.ablation_depth_mm
        ));
        s.push_str("}");
        s
    }

    /// Serializes a compliant HL7 FHIR Release 4 DiagnosticReport resource in JSON format.
    pub fn to_fhir_json(&self) -> String {
        let loinc_code = json_escape(self.effective_loinc_code());
        let snomed_code = json_escape(self.effective_snomed_code());
        let patient_id = json_escape(&self.patient_id);
        let surgeon_id = json_escape(&self.surgeon_id);
        let ts = json_escape(&self.timestamp_utc);

        let mut s = String::with_capacity(2048);
        s.push_str("{\n");
        s.push_str("  \"resourceType\": \"DiagnosticReport\",\n");
        s.push_str(&format!("  \"id\": \"resection-stage-{}\",\n", self.stage_index));
        s.push_str("  \"status\": \"final\",\n");
        s.push_str("  \"category\": [\n    {\n");
        s.push_str("      \"coding\": [\n        {\n");
        s.push_str("          \"system\": \"http://terminology.hl7.org/CodeSystem/v2-0074\",\n");
        s.push_str("          \"code\": \"SP\",\n");
        s.push_str("          \"display\": \"Surgical Pathology\"\n");
        s.push_str("        }\n      ]\n    }\n  ],\n");
        s.push_str("  \"code\": {\n");
        s.push_str("    \"coding\": [\n      {\n");
        s.push_str("        \"system\": \"http://loinc.org\",\n");
        s.push_str(&format!("        \"code\": \"{}\",\n", loinc_code));
        s.push_str("        \"display\": \"Pathology study\"\n");
        s.push_str("      }\n    ],\n");
        s.push_str("    \"text\": \"SurgicalCore Real-Time Optical Margin Clearance Analysis\"\n");
        s.push_str("  },\n");
        s.push_str(&format!("  \"subject\": {{\n    \"identifier\": {{ \"system\": \"urn:surgicalcore:mrn\", \"value\": \"{}\" }},\n    \"display\": \"Patient {}\"\n  }},\n", patient_id, patient_id));
        s.push_str(&format!("  \"effectiveDateTime\": \"{}\",\n", ts));
        s.push_str("  \"performer\": [\n    {\n");
        s.push_str(&format!("      \"identifier\": {{ \"system\": \"urn:surgicalcore:practitioner\", \"value\": \"{}\" }},\n", surgeon_id));
        s.push_str(&format!("      \"display\": \"Attending Surgeon {}\"\n", surgeon_id));
        s.push_str("    }\n  ],\n");
        s.push_str("  \"result\": [\n");
        s.push_str(&format!("    {{\"reference\": \"#margin-observation-{}\"}},\n", self.stage_index));
        s.push_str(&format!("    {{\"reference\": \"#dosimetry-observation-{}\"}}\n", self.stage_index));
        s.push_str("  ],\n");
        s.push_str("  \"contained\": [\n");
        s.push_str("    {\n");
        s.push_str("      \"resourceType\": \"Observation\",\n");
        s.push_str(&format!("      \"id\": \"margin-observation-{}\",\n", self.stage_index));
        s.push_str("      \"status\": \"final\",\n");
        s.push_str("      \"code\": {\n");
        s.push_str(&format!(
            "        \"coding\": [{{\"system\": \"http://loinc.org\", \"code\": \"{}\", \"display\": \"Margin Clearance Percentage\"}}]\n",
            loinc_code
        ));
        s.push_str("      },\n");
        s.push_str(&format!("      \"valueQuantity\": {{\"value\": {:.2}, \"unit\": \"%\", \"system\": \"http://unitsofmeasure.org\", \"code\": \"%\"}}\n", self.margin_clearance_percent));
        s.push_str("    },\n");
        s.push_str("    {\n");
        s.push_str("      \"resourceType\": \"Observation\",\n");
        s.push_str(&format!("      \"id\": \"dosimetry-observation-{}\",\n", self.stage_index));
        s.push_str("      \"status\": \"final\",\n");
        s.push_str("      \"code\": {\n");
        s.push_str(&format!(
            "        \"coding\": [{{\"system\": \"http://snomed.info/sct\", \"code\": \"{}\", \"display\": \"Surgical ablation dosimetry\"}}]\n",
            snomed_code
        ));
        s.push_str("      },\n");
        s.push_str(&format!("      \"valueQuantity\": {{\"value\": {:.2}, \"unit\": \"J\", \"system\": \"http://unitsofmeasure.org\", \"code\": \"J\"}},\n", self.laser_energy_joules));
        s.push_str(&format!("      \"note\": [{{\"text\": \"Ablation Depth: {:.3} mm\"}}]\n", self.ablation_depth_mm));
        s.push_str("    }\n");
        s.push_str("  ]\n");
        s.push_str("}");
        s
    }
}
