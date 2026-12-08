#pragma once

#include "enterprise_types.hpp"
#include "cockpit_types.hpp"
#include <vector>
#include <memory>
#include <string>

namespace SurgicalCore::AdminPortal {

// 1. Encrypted Local Store Interface (SQLCipher / AES-256 fallback)
class IEncryptedLocalStore {
public:
    virtual ~IEncryptedLocalStore() = default;

    virtual bool save_user(const UserAccount& user) = 0;
    virtual bool get_user(const std::string& username, UserAccount& out_user) = 0;
    virtual std::vector<UserAccount> list_users() = 0;

    virtual bool cache_patient_worklist(const std::vector<SurgicalCore::Cockpit::PatientRecord>& patients) = 0;
    virtual std::vector<SurgicalCore::Cockpit::PatientRecord> get_cached_worklist() = 0;

    virtual bool save_calibration_record(const GalvoCalibrationRecord& record) = 0;
    virtual std::vector<GalvoCalibrationRecord> get_calibration_history() = 0;

    virtual bool save_indication_packet(const std::string& cart_id, const std::string& packet_json) {
        (void)cart_id;
        (void)packet_json;
        return false;
    }
    virtual bool load_indication_packet(const std::string& cart_id, std::string& out_packet_json) const {
        (void)cart_id;
        (void)out_packet_json;
        return false;
    }
    virtual bool clear_indication_packet(const std::string& cart_id) {
        (void)cart_id;
        return false;
    }
    virtual bool save_commissioned_state(const std::string& cart_id, bool commissioned) {
        (void)cart_id;
        (void)commissioned;
        return false;
    }
    [[nodiscard]] virtual bool is_commissioned(const std::string& cart_id) const {
        (void)cart_id;
        return false;
    }
};

// 2. FDA 21 CFR Part 11 Append-Only Audit Logger Interface
class IFDAAuditLogger {
public:
    virtual ~IFDAAuditLogger() = default;

    virtual uint64_t log_action(
        const std::string& operator_id,
        UserRole role,
        const std::string& action_type,
        const std::string& details) = 0;

    [[nodiscard]] virtual std::vector<AuditLogEntry> get_audit_trail() const = 0;
    [[nodiscard]] virtual bool verify_chain_integrity() const = 0;
    [[nodiscard]] virtual std::string export_signed_certificate() const = 0;
};

// 3. DICOM Store-and-Forward Spool Cache Interface
class IDICOMSpoolManager {
public:
    virtual ~IDICOMSpoolManager() = default;

    virtual bool spool_wsi_frame(const DICOMWSIFrame& frame) = 0;
    [[nodiscard]] virtual size_t get_pending_spool_count() const = 0;
    virtual bool flush_spool_to_pacs(const DICOMConfig& config) = 0;
    virtual void clear_spool() = 0;
};

// 4. Surgical Black Box Flight Recorder Interface
class IFlightRecorder {
public:
    virtual ~IFlightRecorder() = default;

    virtual void record_sample(const TelemetrySample& sample) = 0;
    [[nodiscard]] virtual std::vector<TelemetrySample> dump_last_n_seconds(uint32_t seconds) const = 0;
    [[nodiscard]] virtual size_t get_total_recorded_samples() const noexcept = 0;
    virtual void flush_to_disk() = 0;
};

// 5. Enterprise RBAC Manager Interface
class IEnterpriseRBACManager {
public:
    virtual ~IEnterpriseRBACManager() = default;

    virtual bool authenticate(const std::string& username, const std::string& password, UserAccount& out_user) = 0;
    virtual bool authenticate_rfid(const std::string& badge_id, UserAccount& out_user) = 0;
    virtual bool sync_ldap_directory(const std::string& ldap_server_url) = 0;
    [[nodiscard]] virtual bool has_permission(UserRole role, const std::string& operation) const noexcept = 0;
};

// 6. Biomedical Calibration Engine Interface
class IBiomedicalCalibrator {
public:
    virtual ~IBiomedicalCalibrator() = default;

    virtual bool run_galvo_step_response_test(GalvoCalibrationRecord& out_record) = 0;
    virtual bool run_optical_power_test(float expected_watts, GalvoCalibrationRecord& out_record) = 0;
    [[nodiscard]] virtual bool is_calibration_permitted() const = 0;
};

// 7. Hospital DICOM & EHR Gateway Interface
class IHospitalEnterpriseGateway {
public:
    virtual ~IHospitalEnterpriseGateway() = default;

    virtual bool test_pacs_echo(const DICOMConfig& config) = 0;
    virtual std::vector<SurgicalCore::Cockpit::PatientRecord> query_modality_worklist(const DICOMConfig& config) = 0;
    virtual bool push_fhir_procedure_report(const FHIRProcedureResource& proc, const std::string& fhir_server_url) = 0;
};

} // namespace SurgicalCore::AdminPortal
