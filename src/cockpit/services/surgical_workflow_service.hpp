#pragma once

#include "cockpit_services.hpp"
#include "safety_interface.hpp"
#include <mutex>
#include <memory>

namespace SurgicalCore::Cockpit {

class SurgicalWorkflowService : public ISurgicalWorkflowService {
public:
    explicit SurgicalWorkflowService(
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine);
    ~SurgicalWorkflowService() override = default;

    void start_session(const PatientRecord& patient, const SurgeonCredentials& surgeon) override;
    [[nodiscard]] PatientRecord get_active_patient() const override;
    [[nodiscard]] SurgeonCredentials get_active_surgeon() const override;

    bool run_preflight_checks() override;
    [[nodiscard]] bool is_preflight_passed() const noexcept override;

    [[nodiscard]] uint32_t get_current_stage_index() const noexcept override;
    [[nodiscard]] StageClearanceMetrics get_stage_metrics() const override;

    bool authorize_ablation_plan(const std::string& pin_or_token) override;
    [[nodiscard]] bool is_ablation_authorized() const noexcept override;

    bool execute_stage_ablation() override;

    StageClearanceMetrics verify_stage_clearance() override;

    bool advance_to_next_stage() override;
    bool conclude_procedure() override;
    [[nodiscard]] bool is_procedure_concluded() const noexcept override;

private:
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine_;

    mutable std::mutex mutex_;
    PatientRecord active_patient_{};
    SurgeonCredentials active_surgeon_{};

    bool preflight_passed_{false};
    bool plan_authorized_{false};
    bool procedure_concluded_{false};

    uint32_t current_stage_{1};
    StageClearanceMetrics current_metrics_{};
};

} // namespace SurgicalCore::Cockpit
