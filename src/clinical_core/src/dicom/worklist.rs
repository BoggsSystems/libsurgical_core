use crate::dicom::dicomweb::DicomWebClient;
use crate::tls13::TlsConfig;

#[derive(Debug, Clone)]
pub struct DicomPatientRecord {
    pub patient_id: String,
    pub full_name: String,
    pub birth_date: String,
    pub gender: String,
    pub accession_number: String,
    pub anatomical_location: String,
    pub presumptive_diagnosis: String,
    pub scheduled_stage: u32,
}

impl DicomPatientRecord {
    pub fn mock_cohort() -> Vec<Self> {
        vec![
            DicomPatientRecord {
                patient_id: "MRN_839201".to_string(),
                full_name: "Jane Doe".to_string(),
                birth_date: "1968-04-12".to_string(),
                gender: "F".to_string(),
                accession_number: "ACC_839201".to_string(),
                anatomical_location: "Target Site A (Primary Margin)".to_string(),
                presumptive_diagnosis: "Focal High-Grade Neoplasm".to_string(),
                scheduled_stage: 2,
            },
            DicomPatientRecord {
                patient_id: "MRN_502114".to_string(),
                full_name: "Robert Smith".to_string(),
                birth_date: "1954-11-23".to_string(),
                gender: "M".to_string(),
                accession_number: "ACC_502114".to_string(),
                anatomical_location: "Target Site B (Anterior Resection Bed)".to_string(),
                presumptive_diagnosis: "Infiltrative Solid-Tissue Neoplasm".to_string(),
                scheduled_stage: 1,
            },
            DicomPatientRecord {
                patient_id: "MRN_774920".to_string(),
                full_name: "Eleanor Vance".to_string(),
                birth_date: "1975-08-30".to_string(),
                gender: "F".to_string(),
                accession_number: "ACC_774920".to_string(),
                anatomical_location: "Target Site C (Lateral Margin Zone)".to_string(),
                presumptive_diagnosis: "High-Grade Intraepithelial Dysplasia".to_string(),
                scheduled_stage: 2,
            },
            DicomPatientRecord {
                patient_id: "MRN_194827".to_string(),
                full_name: "William Davis".to_string(),
                birth_date: "1961-02-14".to_string(),
                gender: "M".to_string(),
                accession_number: "ACC_194827".to_string(),
                anatomical_location: "Target Site D (Deep Resection Cavity)".to_string(),
                presumptive_diagnosis: "Microinvasive Neoplastic Lesion".to_string(),
                scheduled_stage: 1,
            },
        ]
    }
}

pub struct DicomWorklistClient {
    dicomweb: DicomWebClient,
}

impl DicomWorklistClient {
    pub fn new(pacs_url: &str) -> Self {
        Self {
            dicomweb: DicomWebClient::new(pacs_url),
        }
    }

    pub fn set_tls_config(&mut self, tls_config: TlsConfig) {
        self.dicomweb.set_tls_config(tls_config);
    }

    pub fn set_bearer_token(&mut self, token: Option<String>) {
        self.dicomweb.set_bearer_token(token);
    }

    /// Fetches the scheduled surgical oncology worklist via QIDO-RS (`https://` / `http://`)
    /// or returns the deterministic mock cohort when configured with `mock://` or empty URL.
    pub fn fetch_worklist_strict(&self) -> Result<Vec<DicomPatientRecord>, String> {
        if self.dicomweb.is_mock() {
            return Ok(DicomPatientRecord::mock_cohort());
        }
        match self.dicomweb.qido_workitems() {
            Ok(records) => Ok(records),
            Err(workitems_err) if workitems_err.contains("HTTP 404") => {
                self.dicomweb.qido_studies()
            }
            Err(err) => Err(err),
        }
    }

    pub fn fetch_worklist(&self) -> Vec<DicomPatientRecord> {
        self.fetch_worklist_strict().unwrap_or_default()
    }
}
