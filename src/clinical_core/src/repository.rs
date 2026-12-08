use crate::circuit_breaker::{CircuitBreaker, CircuitState};
use crate::dicom::{DicomPatientRecord, DicomVolumetricBuilder, DicomWorklistClient, VolumetricMetadata};
use crate::fhir::{FhirDispatcher, FhirStageReport};
use crate::spooler::{JobState, OutboxJob, TransactionalOutbox};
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
    worklist_client: DicomWorklistClient,
    outbox: TransactionalOutbox,
    circuit_breaker: RwLock<CircuitBreaker>,
    fhir_dispatcher: FhirDispatcher,
    job_counter: AtomicU64,
}

impl ClinicalRepository {
    pub fn new(storage_path: &str, pacs_url: &str, fhir_url: &str) -> Self {
        Self {
            worklist_client: DicomWorklistClient::new(pacs_url),
            outbox: TransactionalOutbox::new(storage_path, pacs_url, fhir_url),
            circuit_breaker: RwLock::new(CircuitBreaker::new(3, 30)),
            fhir_dispatcher: FhirDispatcher::new(fhir_url),
            job_counter: AtomicU64::new(1000),
        }
    }

    pub fn fetch_worklist(&self) -> Vec<DicomPatientRecord> {
        self.worklist_client.fetch_worklist()
    }

    /// Primary Stage Export routine:
    /// 1. Assembles standard DICOM Part 10 byte stream from raw 3D voxels.
    /// 2. Assembles FHIR R4 DiagnosticReport.
    /// 3. Atomically commits to the Transactional Outbox.
    /// Takes zero-copy reference to volume_slice.
    pub fn export_stage(&self, req: StageExportRequest, volume_slice: &[u8]) -> Result<String, String> {
        let job_id = format!("JOB_SC_{}", self.job_counter.fetch_add(1, Ordering::SeqCst));
        let study_uid = format!("1.2.826.0.1.3680043.9.7128.{}", req.patient_id.replace("MRN_", ""));
        let series_uid = format!("{}.{}", study_uid, req.stage_index);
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

        // 2. FHIR report build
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

        // 3. Atomically enqueue to Transactional Outbox
        let job = OutboxJob {
            job_id: job_id.clone(),
            patient_id: req.patient_id,
            stage_index: req.stage_index,
            dicom_payload: Arc::new(dicom_bytes),
            fhir_payload: fhir_json,
            state: JobState::Pending,
            retry_count: 0,
        };

        self.outbox.enqueue(job);
        Ok(job_id)
    }

    pub fn drain_spool(&self) -> usize {
        let cb = self.circuit_breaker.read().unwrap();
        let can_send = cb.allow_request();
        self.outbox.drain(can_send)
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
