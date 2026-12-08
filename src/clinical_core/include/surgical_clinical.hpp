#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>
#include <memory>
#include <stdexcept>

namespace SurgicalCore::Clinical {

// C-ABI struct layouts matching Rust #[repr(C)]
extern "C" {

struct ClinicalPatientRecord {
    char patient_id[64];
    char full_name[128];
    char birth_date[32];
    char gender[8];
    char accession_number[64];
    char anatomical_location[128];
    char presumptive_diagnosis[128];
    uint32_t scheduled_stage;
};

struct ClinicalStageExportRequest {
    const char* patient_id;
    const char* surgeon_id;
    uint32_t stage_index;
    float margin_clearance_percent;
    float laser_energy_joules;
    float ablation_depth_mm;
    uint32_t dim_x;
    uint32_t dim_y;
    uint32_t dim_z;
    const char* procedure_snomed_code;
    const char* report_loinc_code;
};

struct ClinicalSpoolStats {
    size_t pending_count;
    size_t completed_count;
    size_t failed_count;
    uint32_t circuit_state;
};

// Opaque Rust pointer
struct ClinicalRepositoryHandle;

ClinicalRepositoryHandle* surgical_clinical_create(
    const char* storage_path,
    const char* pacs_url,
    const char* fhir_url);

void surgical_clinical_destroy(ClinicalRepositoryHandle* repo);

int surgical_clinical_fetch_worklist(
    const ClinicalRepositoryHandle* repo,
    ClinicalPatientRecord* out_records,
    size_t max_records,
    size_t* out_count);

int surgical_clinical_export_stage(
    const ClinicalRepositoryHandle* repo,
    const ClinicalStageExportRequest* request,
    const uint8_t* volume_bytes,
    size_t volume_len,
    char* out_job_id,
    size_t job_id_max_len);

int surgical_clinical_drain_spool(
    const ClinicalRepositoryHandle* repo,
    size_t* out_processed_count);

int surgical_clinical_get_spool_stats(
    const ClinicalRepositoryHandle* repo,
    ClinicalSpoolStats* out_stats);

int surgical_clinical_set_circuit_state(
    const ClinicalRepositoryHandle* repo,
    uint32_t state);

} // extern "C"

// C++ Modern Domain Structs
struct PatientRecord {
    std::string patient_id;
    std::string full_name;
    std::string birth_date;
    std::string gender;
    std::string accession_number;
    std::string anatomical_location;
    std::string presumptive_diagnosis;
    uint32_t scheduled_stage{1};
};

struct StageExportRequest {
    std::string patient_id;
    std::string surgeon_id;
    uint32_t stage_index{1};
    float margin_clearance_percent{0.0f};
    float laser_energy_joules{0.0f};
    float ablation_depth_mm{0.0f};
    uint32_t dim_x{256};
    uint32_t dim_y{256};
    uint32_t dim_z{128};
    std::string procedure_snomed_code{};
    std::string report_loinc_code{};
};

enum class CircuitState : uint32_t {
    Closed = 0,
    Open = 1,
    HalfOpen = 2
};

struct SpoolStats {
    size_t pending_count{0};
    size_t completed_count{0};
    size_t failed_count{0};
    CircuitState circuit_state{CircuitState::Closed};
};

// C++ Modern RAII Wrapper around the Rust Clinical Core
class ClinicalRepository {
public:
    ClinicalRepository(const std::string& storage_path = "clinical_spool.db",
                       const std::string& pacs_url = "http://127.0.0.1:8042",
                       const std::string& fhir_url = "http://127.0.0.1:8080/fhir") {
        handle_ = surgical_clinical_create(storage_path.c_str(), pacs_url.c_str(), fhir_url.c_str());
        if (!handle_) {
            throw std::runtime_error("Failed to initialize Rust surgical_clinical repository");
        }
    }

    ~ClinicalRepository() {
        if (handle_) {
            surgical_clinical_destroy(handle_);
            handle_ = nullptr;
        }
    }

    // Disable copy, allow move
    ClinicalRepository(const ClinicalRepository&) = delete;
    ClinicalRepository& operator=(const ClinicalRepository&) = delete;
    ClinicalRepository(ClinicalRepository&& other) noexcept : handle_(other.handle_) {
        other.handle_ = nullptr;
    }
    ClinicalRepository& operator=(ClinicalRepository&& other) noexcept {
        if (this != &other) {
            if (handle_) surgical_clinical_destroy(handle_);
            handle_ = other.handle_;
            other.handle_ = nullptr;
        }
        return *this;
    }

    std::vector<PatientRecord> fetch_worklist() const {
        ClinicalPatientRecord buffer[32];
        size_t count = 0;
        int res = surgical_clinical_fetch_worklist(handle_, buffer, 32, &count);
        if (res != 0) return {};

        std::vector<PatientRecord> records;
        records.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            records.push_back({
                buffer[i].patient_id,
                buffer[i].full_name,
                buffer[i].birth_date,
                buffer[i].gender,
                buffer[i].accession_number,
                buffer[i].anatomical_location,
                buffer[i].presumptive_diagnosis,
                buffer[i].scheduled_stage
            });
        }
        return records;
    }

    bool export_stage(const StageExportRequest& req, const uint8_t* volume_bytes, size_t volume_len, std::string& out_job_id) {
        ClinicalStageExportRequest c_req{};
        c_req.patient_id = req.patient_id.c_str();
        c_req.surgeon_id = req.surgeon_id.c_str();
        c_req.stage_index = req.stage_index;
        c_req.margin_clearance_percent = req.margin_clearance_percent;
        c_req.laser_energy_joules = req.laser_energy_joules;
        c_req.ablation_depth_mm = req.ablation_depth_mm;
        c_req.dim_x = req.dim_x;
        c_req.dim_y = req.dim_y;
        c_req.dim_z = req.dim_z;
        c_req.procedure_snomed_code = req.procedure_snomed_code.empty() ? nullptr : req.procedure_snomed_code.c_str();
        c_req.report_loinc_code = req.report_loinc_code.empty() ? nullptr : req.report_loinc_code.c_str();

        char job_buf[128] = {0};
        int res = surgical_clinical_export_stage(handle_, &c_req, volume_bytes, volume_len, job_buf, sizeof(job_buf));
        if (res == 0) {
            out_job_id = job_buf;
            return true;
        }
        return false;
    }

    size_t drain_spool() const {
        size_t processed = 0;
        surgical_clinical_drain_spool(handle_, &processed);
        return processed;
    }

    SpoolStats get_spool_stats() const {
        ClinicalSpoolStats raw{};
        surgical_clinical_get_spool_stats(handle_, &raw);
        return {
            raw.pending_count,
            raw.completed_count,
            raw.failed_count,
            static_cast<CircuitState>(raw.circuit_state)
        };
    }

    void set_circuit_state(CircuitState state) {
        surgical_clinical_set_circuit_state(handle_, static_cast<uint32_t>(state));
    }

private:
    ClinicalRepositoryHandle* handle_{nullptr};
};

} // namespace SurgicalCore::Clinical
