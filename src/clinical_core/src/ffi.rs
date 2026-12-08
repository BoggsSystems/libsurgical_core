use crate::circuit_breaker::CircuitState;
use crate::repository::{ClinicalRepository, StageExportRequest};
use std::ffi::CStr;
use std::os::raw::{c_char, c_float, c_int, c_uchar, c_uint};
use std::slice;

#[repr(C)]
pub struct ClinicalPatientRecord {
    pub patient_id: [c_char; 64],
    pub full_name: [c_char; 128],
    pub birth_date: [c_char; 32],
    pub gender: [c_char; 8],
    pub accession_number: [c_char; 64],
    pub anatomical_location: [c_char; 128],
    pub presumptive_diagnosis: [c_char; 128],
    pub scheduled_stage: c_uint,
}

#[repr(C)]
pub struct ClinicalStageExportRequest {
    pub patient_id: *const c_char,
    pub surgeon_id: *const c_char,
    pub stage_index: c_uint,
    pub margin_clearance_percent: c_float,
    pub laser_energy_joules: c_float,
    pub ablation_depth_mm: c_float,
    pub dim_x: c_uint,
    pub dim_y: c_uint,
    pub dim_z: c_uint,
    pub procedure_snomed_code: *const c_char,
    pub report_loinc_code: *const c_char,
}

#[repr(C)]
pub struct ClinicalSpoolStats {
    pub pending_count: usize,
    pub completed_count: usize,
    pub failed_count: usize,
    pub circuit_state: c_uint,
}

fn copy_str_to_c_buf(src: &str, dst: &mut [c_char]) {
    let bytes = src.as_bytes();
    let max_len = dst.len().saturating_sub(1);
    let copy_len = bytes.len().min(max_len);
    for i in 0..copy_len {
        dst[i] = bytes[i] as c_char;
    }
    dst[copy_len] = 0;
}

unsafe fn opt_non_empty_cstr(ptr: *const c_char) -> Option<String> {
    if ptr.is_null() {
        return None;
    }
    match CStr::from_ptr(ptr).to_str() {
        Ok(s) if !s.trim().is_empty() => Some(s.to_string()),
        _ => None,
    }
}

#[no_mangle]
pub unsafe extern "C" fn surgical_clinical_create(
    storage_path: *const c_char,
    pacs_url: *const c_char,
    fhir_url: *const c_char,
) -> *mut ClinicalRepository {
    let path = if storage_path.is_null() {
        "clinical_spool.db"
    } else {
        CStr::from_ptr(storage_path).to_str().unwrap_or("clinical_spool.db")
    };
    let pacs = if pacs_url.is_null() {
        "http://127.0.0.1:8042"
    } else {
        CStr::from_ptr(pacs_url).to_str().unwrap_or("http://127.0.0.1:8042")
    };
    let fhir = if fhir_url.is_null() {
        "http://127.0.0.1:8080/fhir"
    } else {
        CStr::from_ptr(fhir_url).to_str().unwrap_or("http://127.0.0.1:8080/fhir")
    };

    let repo = Box::new(ClinicalRepository::new(path, pacs, fhir));
    Box::into_raw(repo)
}

#[no_mangle]
pub unsafe extern "C" fn surgical_clinical_destroy(repo: *mut ClinicalRepository) {
    if !repo.is_null() {
        drop(Box::from_raw(repo));
    }
}

#[no_mangle]
pub unsafe extern "C" fn surgical_clinical_fetch_worklist(
    repo: *const ClinicalRepository,
    out_records: *mut ClinicalPatientRecord,
    max_records: usize,
    out_count: *mut usize,
) -> c_int {
    if repo.is_null() || out_records.is_null() || out_count.is_null() {
        return -1;
    }

    let repo_ref = &*repo;
    let list = repo_ref.fetch_worklist();
    let count = list.len().min(max_records);

    let records_slice = slice::from_raw_parts_mut(out_records, count);
    for (i, rec) in list.iter().take(count).enumerate() {
        copy_str_to_c_buf(&rec.patient_id, &mut records_slice[i].patient_id);
        copy_str_to_c_buf(&rec.full_name, &mut records_slice[i].full_name);
        copy_str_to_c_buf(&rec.birth_date, &mut records_slice[i].birth_date);
        copy_str_to_c_buf(&rec.gender, &mut records_slice[i].gender);
        copy_str_to_c_buf(&rec.accession_number, &mut records_slice[i].accession_number);
        copy_str_to_c_buf(&rec.anatomical_location, &mut records_slice[i].anatomical_location);
        copy_str_to_c_buf(&rec.presumptive_diagnosis, &mut records_slice[i].presumptive_diagnosis);
        records_slice[i].scheduled_stage = rec.scheduled_stage;
    }

    *out_count = count;
    0
}

#[no_mangle]
pub unsafe extern "C" fn surgical_clinical_export_stage(
    repo: *const ClinicalRepository,
    request: *const ClinicalStageExportRequest,
    volume_bytes: *const c_uchar,
    volume_len: usize,
    out_job_id: *mut c_char,
    job_id_max_len: usize,
) -> c_int {
    if repo.is_null() || request.is_null() {
        return -1;
    }

    let repo_ref = &*repo;
    let req_ref = &*request;

    let patient_id = if req_ref.patient_id.is_null() {
        "UNKNOWN".to_string()
    } else {
        CStr::from_ptr(req_ref.patient_id).to_str().unwrap_or("UNKNOWN").to_string()
    };

    let surgeon_id = if req_ref.surgeon_id.is_null() {
        "SURGEON_01".to_string()
    } else {
        CStr::from_ptr(req_ref.surgeon_id).to_str().unwrap_or("SURGEON_01").to_string()
    };

    let volume_slice = if volume_bytes.is_null() || volume_len == 0 {
        &[]
    } else {
        slice::from_raw_parts(volume_bytes, volume_len)
    };

    let procedure_snomed_code = opt_non_empty_cstr(req_ref.procedure_snomed_code);
    let report_loinc_code = opt_non_empty_cstr(req_ref.report_loinc_code);

    let stage_req = StageExportRequest {
        patient_id,
        surgeon_id,
        stage_index: req_ref.stage_index,
        margin_clearance_percent: req_ref.margin_clearance_percent,
        laser_energy_joules: req_ref.laser_energy_joules,
        ablation_depth_mm: req_ref.ablation_depth_mm,
        dim_x: req_ref.dim_x,
        dim_y: req_ref.dim_y,
        dim_z: req_ref.dim_z,
        procedure_snomed_code,
        report_loinc_code,
    };

    match repo_ref.export_stage(stage_req, volume_slice) {
        Ok(job_id) => {
            if !out_job_id.is_null() && job_id_max_len > 0 {
                let dst = slice::from_raw_parts_mut(out_job_id, job_id_max_len);
                copy_str_to_c_buf(&job_id, dst);
            }
            0
        }
        Err(_) => -1,
    }
}

#[no_mangle]
pub unsafe extern "C" fn surgical_clinical_drain_spool(
    repo: *const ClinicalRepository,
    out_processed_count: *mut usize,
) -> c_int {
    if repo.is_null() {
        return -1;
    }
    let repo_ref = &*repo;
    let processed = repo_ref.drain_spool();
    if !out_processed_count.is_null() {
        *out_processed_count = processed;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn surgical_clinical_get_spool_stats(
    repo: *const ClinicalRepository,
    out_stats: *mut ClinicalSpoolStats,
) -> c_int {
    if repo.is_null() || out_stats.is_null() {
        return -1;
    }
    let repo_ref = &*repo;
    let stats = repo_ref.get_spool_stats();
    (*out_stats).pending_count = stats.pending_count;
    (*out_stats).completed_count = stats.completed_count;
    (*out_stats).failed_count = stats.failed_count;
    (*out_stats).circuit_state = stats.circuit_state;
    0
}

#[no_mangle]
pub unsafe extern "C" fn surgical_clinical_set_circuit_state(
    repo: *const ClinicalRepository,
    state: c_uint,
) -> c_int {
    if repo.is_null() {
        return -1;
    }
    let repo_ref = &*repo;
    let circuit_state = match state {
        0 => CircuitState::Closed,
        1 => CircuitState::Open,
        2 => CircuitState::HalfOpen,
        _ => return -1,
    };
    repo_ref.set_circuit_state(circuit_state);
    0
}
