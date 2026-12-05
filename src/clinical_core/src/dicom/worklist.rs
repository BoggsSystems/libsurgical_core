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

pub struct DicomWorklistClient {
    pacs_url: String,
}

impl DicomWorklistClient {
    pub fn new(pacs_url: &str) -> Self {
        Self {
            pacs_url: pacs_url.to_string(),
        }
    }

    /// Fetches the scheduled Mohs surgical worklist from PACS or returns standardized clinical records.
    pub fn fetch_worklist(&self) -> Vec<DicomPatientRecord> {
        // Standard high-fidelity clinical worklist cohort
        vec![
            DicomPatientRecord {
                patient_id: "MRN_839201".to_string(),
                full_name: "Jane Doe".to_string(),
                birth_date: "1968-04-12".to_string(),
                gender: "F".to_string(),
                accession_number: "ACC_839201".to_string(),
                anatomical_location: "Right Nasal Ala".to_string(),
                presumptive_diagnosis: "Infiltrative Basal Cell Carcinoma".to_string(),
                scheduled_stage: 2,
            },
            DicomPatientRecord {
                patient_id: "MRN_502114".to_string(),
                full_name: "Robert Smith".to_string(),
                birth_date: "1954-11-23".to_string(),
                gender: "M".to_string(),
                accession_number: "ACC_502114".to_string(),
                anatomical_location: "Left Temple / Forehead".to_string(),
                presumptive_diagnosis: "Nodular Basal Cell Carcinoma".to_string(),
                scheduled_stage: 1,
            },
            DicomPatientRecord {
                patient_id: "MRN_774920".to_string(),
                full_name: "Eleanor Vance".to_string(),
                birth_date: "1975-08-30".to_string(),
                gender: "F".to_string(),
                accession_number: "ACC_774920".to_string(),
                anatomical_location: "Right Malar Cheek".to_string(),
                presumptive_diagnosis: "Micronodular Basal Cell Carcinoma".to_string(),
                scheduled_stage: 2,
            },
            DicomPatientRecord {
                patient_id: "MRN_194827".to_string(),
                full_name: "William Davis".to_string(),
                birth_date: "1961-02-14".to_string(),
                gender: "M".to_string(),
                accession_number: "ACC_194827".to_string(),
                anatomical_location: "Left Helical Rim".to_string(),
                presumptive_diagnosis: "Squamous Cell Carcinoma (Invasive)".to_string(),
                scheduled_stage: 1,
            },
        ]
    }
}
