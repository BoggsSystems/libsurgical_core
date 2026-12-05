pub struct FhirStageReport {
    pub patient_id: String,
    pub surgeon_id: String,
    pub stage_index: u32,
    pub margin_clearance_percent: f32,
    pub laser_energy_joules: f32,
    pub ablation_depth_mm: f32,
    pub timestamp_utc: String,
}

impl FhirStageReport {
    /// Serializes a compliant HL7 FHIR Release 4 DiagnosticReport bundle in JSON format.
    pub fn to_fhir_json(&self) -> String {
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
        s.push_str("        \"code\": \"74043-1\",\n");
        s.push_str("        \"display\": \"Surgical margin status in excision specimen\"\n");
        s.push_str("      }\n    ],\n");
        s.push_str("    \"text\": \"SurgicalCore Real-Time Optical Margin Clearance Analysis\"\n");
        s.push_str("  },\n");
        s.push_str(&format!("  \"subject\": {{\n    \"reference\": \"Patient/{}\"\n  }},\n", self.patient_id));
        s.push_str(&format!("  \"effectiveDateTime\": \"{}\",\n", self.timestamp_utc));
        s.push_str("  \"performer\": [\n    {\n");
        s.push_str(&format!("      \"reference\": \"Practitioner/{}\",\n", self.surgeon_id));
        s.push_str("      \"display\": \"Attending Surgeon\"\n");
        s.push_str("    }\n  ],\n");
        s.push_str("  \"result\": [\n");
        s.push_str(&format!("    {{\"reference\": \"#margin-observation-{}\"}},\n", self.stage_index));
        s.push_str(&format!("    {{\"reference\": \"#ablation-procedure-{}\"}}\n", self.stage_index));
        s.push_str("  ],\n");
        s.push_str("  \"contained\": [\n");
        s.push_str("    {\n");
        s.push_str("      \"resourceType\": \"Observation\",\n");
        s.push_str(&format!("      \"id\": \"margin-observation-{}\",\n", self.stage_index));
        s.push_str("      \"status\": \"final\",\n");
        s.push_str("      \"code\": {\n");
        s.push_str("        \"coding\": [{\"system\": \"http://loinc.org\", \"code\": \"74043-1\", \"display\": \"Margin Clearance Percentage\"}]\n");
        s.push_str("      },\n");
        s.push_str(&format!("      \"valueQuantity\": {{\"value\": {:.2}, \"unit\": \"%\", \"system\": \"http://unitsofmeasure.org\", \"code\": \"%\"}}\n", self.margin_clearance_percent));
        s.push_str("    },\n");
        s.push_str("    {\n");
        s.push_str("      \"resourceType\": \"Procedure\",\n");
        s.push_str(&format!("      \"id\": \"ablation-procedure-{}\",\n", self.stage_index));
        s.push_str("      \"status\": \"completed\",\n");
        s.push_str("      \"code\": {\n");
        s.push_str("        \"coding\": [{\"system\": \"http://snomed.info/sct\", \"code\": \"108022006\", \"display\": \"Optical margin-guided surgical excision\"}]\n");
        s.push_str("      },\n");
        s.push_str(&format!("      \"note\": [{{\"text\": \"Laser Energy: {:.2} J, Ablation Depth: {:.3} mm\"}}]\n", self.laser_energy_joules, self.ablation_depth_mm));
        s.push_str("    }\n");
        s.push_str("  ]\n");
        s.push_str("}");
        s
    }
}
