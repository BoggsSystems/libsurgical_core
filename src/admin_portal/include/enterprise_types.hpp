#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <array>
#include <memory>

namespace SurgicalCore::AdminPortal {

// Role-Based Access Control Roles (IEC 62304 / FDA compliant)
enum class UserRole : uint8_t {
    ATTENDING_SURGEON = 0,
    FELLOW_RESIDENT = 1,
    OR_CIRCULATING_NURSE = 2,
    BIOMED_ENGINEER = 3,
    HOSPITAL_IT_ADMIN = 4
};

[[nodiscard]] inline constexpr const char* user_role_to_string(UserRole role) noexcept {
    switch (role) {
        case UserRole::ATTENDING_SURGEON: return "ATTENDING_SURGEON";
        case UserRole::FELLOW_RESIDENT: return "FELLOW_RESIDENT";
        case UserRole::OR_CIRCULATING_NURSE: return "OR_CIRCULATING_NURSE";
        case UserRole::BIOMED_ENGINEER: return "BIOMED_ENGINEER";
        case UserRole::HOSPITAL_IT_ADMIN: return "HOSPITAL_IT_ADMIN";
        default: return "UNKNOWN";
    }
}

// User Account
struct UserAccount {
    std::string username;
    std::string display_name;
    std::string email;
    UserRole role{UserRole::ATTENDING_SURGEON};
    std::string rfid_badge_id;
    std::string password_hash; // PBKDF2 / Salted hash
    bool is_active{true};
    bool is_ldap_managed{false};
};

// Hospital DICOM Configuration
struct DICOMConfig {
    std::string pacs_ae_title{"HOSP_PACS_01"};
    std::string local_ae_title{"SURGICAL_CORE_01"};
    std::string pacs_ip{"10.20.1.50"};
    uint16_t pacs_port{104};
    bool use_tls{true};
};

// DICOM Whole Slide Imaging (Supplement 145) Frame Metadata
struct DICOMWSIFrame {
    std::string study_instance_uid;
    std::string series_instance_uid;
    std::string sop_instance_uid;
    std::string specimen_id;
    uint32_t pyramid_level{0};
    uint32_t tile_x{0};
    uint32_t tile_y{0};
    uint32_t tile_width{512};
    uint32_t tile_height{512};
    std::vector<uint8_t> pixel_data;
    bool is_spooled{false};
};

// HL7 / FHIR Patient Procedure Resource
struct FHIRProcedureResource {
    std::string procedure_id;
    std::string patient_mrn;
    std::string surgeon_id;
    std::string anatomical_site;
    std::string status{"completed"};
    uint64_t start_time_ns{0};
    uint64_t end_time_ns{0};
    float margin_clearance_percent{100.0f};
    uint32_t stages_completed{1};
    std::string cryptographic_signature;
};

// Biomedical Galvo & Laser Calibration Record
struct GalvoCalibrationRecord {
    uint64_t timestamp_ns{0};
    std::string technician_id;
    float step_rise_time_us{124.5f};      // 10% to 90% rise time (< 150 us nominal)
    float settling_time_us{182.0f};       // Settling within 1% (< 200 us nominal)
    float overshoot_percent{3.2f};
    float ftheta_rmse_um{0.038f};         // Distortion residual RMSE (< 0.05 um)
    float laser_power_measured_w{1.52f};  // Laser power meter reading
    bool is_passed{true};
};

// FDA 21 CFR Part 11 Merkle-Hash Audit Record
struct AuditLogEntry {
    uint64_t entry_id{0};
    uint64_t timestamp_ns{0};
    std::string operator_id;
    UserRole operator_role{UserRole::ATTENDING_SURGEON};
    std::string action_type;             // e.g. "SURGEON_AUTHORIZED_STAGE_1"
    std::string details;
    std::string prev_hash_sha256;       // Hash of previous record (Merkle chain)
    std::string record_hash_sha256;     // SHA256(prev_hash + entry_id + timestamp + action + details)
};

// High-Frequency Black Box Flight Recorder Telemetry Sample (1000 Hz)
struct TelemetrySample {
    uint64_t timestamp_ns{0};
    int16_t galvo_x_counts{0};
    int16_t galvo_y_counts{0};
    float laser_pulse_energy_uj{0.0f};
    float watchdog_displacement_um{0.0f};
    uint8_t shutter_state{0};
    uint8_t interlock_status{0};
};

} // namespace SurgicalCore::AdminPortal
