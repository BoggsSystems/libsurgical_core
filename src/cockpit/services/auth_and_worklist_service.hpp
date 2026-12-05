#pragma once

#include "cockpit_services.hpp"
#include "surgical_clinical.hpp"
#include <vector>
#include <unordered_map>
#include <mutex>
#include <memory>

namespace SurgicalCore::Cockpit {

class PatientWorklistService : public IPatientWorklistService {
public:
    PatientWorklistService();
    ~PatientWorklistService() override = default;

    std::vector<PatientRecord> get_scheduled_worklist() override;
    bool select_patient(const std::string& patient_id, PatientRecord& out_patient) override;
    bool export_dicom_summary(
        const std::string& patient_id,
        const std::string& full_name,
        const std::string& anatomical_location,
        uint32_t stage_index,
        float margin_clearance_percent,
        float residual_tumor_volume,
        std::string& out_instance_id) override;

    SurgicalCore::Clinical::ClinicalRepository* get_clinical_repository() { return clinical_repo_.get(); }

private:
    std::mutex mutex_;
    std::vector<PatientRecord> patients_;
    std::unique_ptr<SurgicalCore::Clinical::ClinicalRepository> clinical_repo_;
};

class CryptographicAuthService : public ICryptographicAuthService {
public:
    CryptographicAuthService();
    ~CryptographicAuthService() override = default;

    bool authenticate_badge(const std::string& badge_id, SurgeonCredentials& out_surgeon) override;
    bool authenticate_pin(const std::string& surgeon_id, const std::string& pin, SurgeonCredentials& out_surgeon) override;
    std::string generate_authorization_token(const std::string& surgeon_id, const std::string& plan_hash) override;

private:
    std::mutex mutex_;
    std::unordered_map<std::string, SurgeonCredentials> registered_surgeons_;
};

} // namespace SurgicalCore::Cockpit
