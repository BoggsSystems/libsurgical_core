#pragma once

#include "cockpit_services.hpp"
#include "safety_interface.hpp"
#include "vulkan_renderer.hpp"
#include <atomic>
#include <mutex>
#include <memory>
#include <vector>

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

    void apply_workstation_profile_reload(const WorkstationProfileReloadState& state) override;
    [[nodiscard]] WorkstationProfileReloadState get_active_profile_state() const override;
    [[nodiscard]] uint64_t get_profile_reload_count() const noexcept override;
    [[nodiscard]] std::string get_safety_floor_badge() const override;
    [[nodiscard]] std::vector<std::string> get_preflight_checks() const override;

    void attach_renderer(std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer);
    void attach_viewport_service(std::shared_ptr<IViewportSyncService> viewport_service);
    void attach_mtls_server(std::shared_ptr<IMtlsProfileServer> mtls_server);

private:
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine_;
    std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer_;
    std::shared_ptr<IViewportSyncService> viewport_service_;
    std::shared_ptr<IMtlsProfileServer> mtls_server_;

    mutable std::mutex mutex_;
    PatientRecord active_patient_{};
    SurgeonCredentials active_surgeon_{};

    bool preflight_passed_{false};
    bool plan_authorized_{false};
    bool procedure_concluded_{false};

    uint32_t current_stage_{1};
    StageClearanceMetrics current_metrics_{};

    WorkstationProfileReloadState active_profile_{};
    std::atomic<uint64_t> profile_reload_count_{0};
};

} // namespace SurgicalCore::Cockpit
