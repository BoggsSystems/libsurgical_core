#pragma once

#include "enterprise_interfaces.hpp"
#include "fpga_bus_interface.hpp"
#include "safety_interface.hpp"
#include <memory>
#include <mutex>

namespace SurgicalCore::AdminPortal {

struct TlsTransportConfig {
    std::string ca_cert_path;
    std::string client_cert_path;
    std::string client_key_path;
    bool require_live_network{false};
};

class EnterpriseRBACManager : public IEnterpriseRBACManager {
public:
    explicit EnterpriseRBACManager(
        std::shared_ptr<IEncryptedLocalStore> local_store,
        TlsTransportConfig tls_config = {});
    ~EnterpriseRBACManager() override = default;

    bool authenticate(const std::string& username, const std::string& password, UserAccount& out_user) override;
    bool authenticate_rfid(const std::string& badge_id, UserAccount& out_user) override;
    bool sync_ldap_directory(const std::string& ldap_server_url) override;
    [[nodiscard]] bool has_permission(UserRole role, const std::string& operation) const noexcept override;

    void set_tls_config(TlsTransportConfig config) { tls_config_ = std::move(config); }

private:
    std::shared_ptr<IEncryptedLocalStore> local_store_;
    TlsTransportConfig tls_config_;
};

class BiomedicalCalibrator : public IBiomedicalCalibrator {
public:
    BiomedicalCalibrator(
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus,
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
        std::shared_ptr<IEncryptedLocalStore> local_store);
    ~BiomedicalCalibrator() override = default;

    bool run_galvo_step_response_test(GalvoCalibrationRecord& out_record) override;
    bool run_optical_power_test(float expected_watts, GalvoCalibrationRecord& out_record) override;
    [[nodiscard]] bool is_calibration_permitted() const override;

private:
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus_;
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine_;
    std::shared_ptr<IEncryptedLocalStore> local_store_;
};

class HospitalEnterpriseGateway : public IHospitalEnterpriseGateway {
public:
    explicit HospitalEnterpriseGateway(TlsTransportConfig tls_config = {});
    ~HospitalEnterpriseGateway() override = default;

    bool test_pacs_echo(const DICOMConfig& config) override;
    std::vector<SurgicalCore::Cockpit::PatientRecord> query_modality_worklist(const DICOMConfig& config) override;
    bool push_fhir_procedure_report(const FHIRProcedureResource& proc, const std::string& fhir_server_url) override;

    void set_tls_config(TlsTransportConfig config) { tls_config_ = std::move(config); }

private:
    TlsTransportConfig tls_config_;
};

} // namespace SurgicalCore::AdminPortal
