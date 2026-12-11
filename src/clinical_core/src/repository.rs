use crate::circuit_breaker::{CircuitBreaker, CircuitState};
use crate::dicom::{DicomPatientRecord, DicomVolumetricBuilder, DicomWorklistClient, VolumetricMetadata};
use crate::fhir::{FhirDispatcher, FhirStageReport};
use crate::spooler::{JobState, OutboxJob, TransactionalOutbox};
use crate::tls13::TlsConfig;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, RwLock};

pub struct StageExportRequest {
    pub patient_id: String,
    pub surgeon_id: String,
    pub stage_index: u32,
    pub margin_clearance_percent: f32,
    pub laser_energy_joules: f32,
    pub ablation_depth_mm: f32,
    pub dim_x: u32,
    pub dim_y: u32,
    pub dim_z: u32,
    pub procedure_snomed_code: Option<String>,
    pub report_loinc_code: Option<String>,
}

#[derive(Debug, Default, Clone, Copy)]
pub struct SpoolStats {
    pub pending_count: usize,
    pub completed_count: usize,
    pub failed_count: usize,
    pub circuit_state: u32,
}

pub struct ClinicalRepository {
    worklist_client: RwLock<DicomWorklistClient>,
    outbox: TransactionalOutbox,
    circuit_breaker: RwLock<CircuitBreaker>,
    fhir_dispatcher: RwLock<FhirDispatcher>,
    job_counter: AtomicU64,
}

fn numeric_uid_component(raw: &str) -> String {
    let stripped = raw
        .trim()
        .strip_prefix("MRN_")
        .or_else(|| raw.trim().strip_prefix("MRN-"))
        .unwrap_or_else(|| raw.trim());
    if !stripped.is_empty()
        && stripped.bytes().all(|b| b.is_ascii_digit())
        && !stripped.starts_with('0')
    {
        return stripped.to_string();
    }
    let mut hash: u64 = 14695981039346656037u64;
    for b in raw.as_bytes() {
        hash ^= *b as u64;
        hash = hash.wrapping_mul(1099511628211u64);
    }
    let val = (hash % 9_000_000_000_000_000_000u64) + 1_000_000_000u64;
    val.to_string()
}

impl ClinicalRepository {
    pub fn new(storage_path: &str, pacs_url: &str, fhir_url: &str) -> Self {
        Self {
            worklist_client: RwLock::new(DicomWorklistClient::new(pacs_url)),
            outbox: TransactionalOutbox::new(storage_path, pacs_url, fhir_url),
            circuit_breaker: RwLock::new(CircuitBreaker::new(3, 30)),
            fhir_dispatcher: RwLock::new(FhirDispatcher::new(fhir_url)),
            job_counter: AtomicU64::new(1000),
        }
    }

    pub fn with_tls_and_token(
        storage_path: &str,
        pacs_url: &str,
        fhir_url: &str,
        tls_config: TlsConfig,
        bearer_token: Option<String>,
    ) -> Self {
        let repo = Self::new(storage_path, pacs_url, fhir_url);
        repo.configure_security(tls_config, bearer_token);
        repo
    }

    pub fn configure_security(&self, tls_config: TlsConfig, bearer_token: Option<String>) {
        {
            let mut wl = self.worklist_client.write().unwrap();
            wl.set_tls_config(tls_config.clone());
            wl.set_bearer_token(bearer_token.clone());
        }
        {
            let mut fhir = self.fhir_dispatcher.write().unwrap();
            fhir.set_tls_config(tls_config.clone());
            fhir.set_bearer_token(bearer_token.clone());
        }
        self.outbox.set_tls_config(tls_config);
        self.outbox.set_bearer_token(bearer_token);
    }

    pub fn set_circuit_breaker_params(&self, failure_threshold: u32, cooldown_seconds: u64) {
        let mut cb = self.circuit_breaker.write().unwrap();
        *cb = CircuitBreaker::new(failure_threshold, cooldown_seconds);
    }

    pub fn fetch_worklist(&self) -> Vec<DicomPatientRecord> {
        self.worklist_client.read().unwrap().fetch_worklist()
    }

    pub fn fetch_worklist_strict(&self) -> Result<Vec<DicomPatientRecord>, String> {
        self.worklist_client.read().unwrap().fetch_worklist_strict()
    }

    /// Primary Stage Export routine:
    /// 1. Assembles standard DICOM Part 10 byte stream from raw 3D voxels.
    /// 2. Assembles FHIR R4 Procedure & DiagnosticReport JSON.
    /// 3. Atomically commits to the Transactional Outbox.
    /// Takes zero-copy reference to volume_slice.
    pub fn export_stage(&self, req: StageExportRequest, volume_slice: &[u8]) -> Result<String, String> {
        let job_id = format!("JOB_SC_{}", self.job_counter.fetch_add(1, Ordering::SeqCst));
        let uid_comp = numeric_uid_component(&req.patient_id);
        let study_uid = format!("1.2.826.0.1.3680043.9.7128.{}", uid_comp);
        let series_uid = format!("{}.{}", study_uid, req.stage_index.max(1));
        let sop_instance_uid = format!("{}.1", series_uid);

        // 1. DICOM volumetric build
        let dicom_builder = DicomVolumetricBuilder::new(VolumetricMetadata {
            patient_id: req.patient_id.clone(),
            patient_name: format!("Patient {}", req.patient_id),
            study_uid,
            series_uid,
            sop_instance_uid,
            modality: "OT".to_string(),
            stage_index: req.stage_index,
            margin_clearance_pct: req.margin_clearance_percent,
            laser_energy_joules: req.laser_energy_joules,
            ablation_depth_mm: req.ablation_depth_mm,
            dim_x: req.dim_x,
            dim_y: req.dim_y,
            dim_z: req.dim_z,
        });
        let dicom_bytes = dicom_builder.build(volume_slice);

        // 2. FHIR Procedure + DiagnosticReport build
        let fhir_report = FhirStageReport {
            patient_id: req.patient_id.clone(),
            surgeon_id: req.surgeon_id.clone(),
            stage_index: req.stage_index,
            margin_clearance_percent: req.margin_clearance_percent,
            laser_energy_joules: req.laser_energy_joules,
            ablation_depth_mm: req.ablation_depth_mm,
            timestamp_utc: "2026-10-29T16:00:00Z".to_string(),
            procedure_snomed_code: req.procedure_snomed_code,
            report_loinc_code: req.report_loinc_code,
        };
        let fhir_json = fhir_report.to_fhir_json();
        let proc_json = fhir_report.to_procedure_json();

        // 3. Atomically enqueue to Transactional Outbox
        let job = OutboxJob {
            job_id: job_id.clone(),
            patient_id: req.patient_id,
            stage_index: req.stage_index,
            dicom_payload: Arc::new(dicom_bytes),
            fhir_payload: fhir_json,
            fhir_procedure_payload: proc_json,
            state: JobState::Pending,
            retry_count: 0,
        };

        self.outbox.enqueue(job);
        Ok(job_id)
    }

    pub fn drain_spool_strict(&self) -> Result<usize, String> {
        self.outbox.drain_with_breaker(&self.circuit_breaker)
    }

    pub fn drain_spool(&self) -> usize {
        self.drain_spool_strict().unwrap_or(0)
    }

    pub fn last_drain_error(&self) -> Option<String> {
        self.outbox.last_error()
    }

    pub fn get_spool_stats(&self) -> SpoolStats {
        let cb = self.circuit_breaker.read().unwrap();
        SpoolStats {
            pending_count: self.outbox.pending_count(),
            completed_count: self.outbox.completed_count(),
            failed_count: self.outbox.failed_count(),
            circuit_state: cb.state() as u32,
        }
    }

    pub fn set_circuit_state(&self, state: CircuitState) {
        let mut cb = self.circuit_breaker.write().unwrap();
        cb.force_state(Some(state));
    }

    pub fn get_job_dicom_payload(&self, job_id: &str) -> Option<Vec<u8>> {
        self.outbox.get_job_dicom_payload(job_id)
    }
}
