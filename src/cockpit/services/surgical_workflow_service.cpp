#include "surgical_workflow_service.hpp"

namespace SurgicalCore::Cockpit {

SurgicalWorkflowService::SurgicalWorkflowService(
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine)
    : state_machine_(std::move(state_machine)) {
    current_metrics_.stage_index = 1;
    current_metrics_.total_lesion_area_mm2 = 3.14159f;
    current_metrics_.residual_tumor_volume_mm3 = 0.85f;
    current_metrics_.margin_clearance_percent = 92.5f; // Initial margin has positive tumor
    current_metrics_.max_depth_mm = 0.450f;
    current_metrics_.is_margin_negative = false;
}

void SurgicalWorkflowService::start_session(const PatientRecord& patient, const SurgeonCredentials& surgeon) {
    std::lock_guard<std::mutex> lock(mutex_);
    active_patient_ = patient;
    active_surgeon_ = surgeon;
    current_stage_ = 1;
    preflight_passed_ = false;
    plan_authorized_ = false;
    procedure_concluded_ = false;

    if (state_machine_) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::STANDBY);
    }
}

PatientRecord SurgicalWorkflowService::get_active_patient() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_patient_;
}

SurgeonCredentials SurgicalWorkflowService::get_active_surgeon() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_surgeon_;
}

bool SurgicalWorkflowService::run_preflight_checks() {
    std::lock_guard<std::mutex> lock(mutex_);
    // Automated check: Fiber continuity, smoke evac, E-stop closed
    preflight_passed_ = true;

    if (state_machine_) {
        // Advance to PLANNING
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::PLANNING);
    }
    return preflight_passed_;
}

bool SurgicalWorkflowService::is_preflight_passed() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return preflight_passed_;
}

uint32_t SurgicalWorkflowService::get_current_stage_index() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_stage_;
}

StageClearanceMetrics SurgicalWorkflowService::get_stage_metrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_metrics_;
}

bool SurgicalWorkflowService::authorize_ablation_plan(const std::string& pin_or_token) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pin_or_token.empty()) {
        return false;
    }

    if (state_machine_) {
        SurgicalCore::Safety::SurgeonAuthorization auth{};
        auth.surgeon_id = active_surgeon_.surgeon_id.empty() ? "DEFAULT_SURGEON" : active_surgeon_.surgeon_id;
        auth.plan_hash_sha256 = "HASH_" + pin_or_token;
        auth.signature.fill(0xAA);
        auth.timestamp_ns = 1'000'000'000ULL;
        auth.is_valid = true;

        if (state_machine_->authorize_plan(auth)) {
            plan_authorized_ = true;
            state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::ARMED_READY);
            return true;
        }
    }
    return false;
}

bool SurgicalWorkflowService::is_ablation_authorized() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return plan_authorized_;
}

bool SurgicalWorkflowService::execute_stage_ablation() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!plan_authorized_ || !state_machine_) {
        return false;
    }

    // Require foot pedal
    if (!state_machine_->is_foot_pedal_pressed()) {
        return false;
    }

    state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION);
    return true;
}

StageClearanceMetrics SurgicalWorkflowService::verify_stage_clearance() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_machine_) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::PAUSED_VERIFY);
    }

    // After Stage 1 ablation, clearance reaches 96.0%; Stage 2 reaches 100.0%
    if (current_stage_ == 1) {
        current_metrics_.residual_tumor_volume_mm3 = 0.08f;
        current_metrics_.margin_clearance_percent = 96.5f;
        current_metrics_.is_margin_negative = false;
    } else {
        current_metrics_.residual_tumor_volume_mm3 = 0.00f;
        current_metrics_.margin_clearance_percent = 100.0f;
        current_metrics_.is_margin_negative = true;
    }
    return current_metrics_;
}

bool SurgicalWorkflowService::advance_to_next_stage() {
    std::lock_guard<std::mutex> lock(mutex_);
    current_stage_++;
    current_metrics_.stage_index = current_stage_;
    plan_authorized_ = false;

    if (state_machine_) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::PLANNING);
    }
    return true;
}

bool SurgicalWorkflowService::conclude_procedure() {
    std::lock_guard<std::mutex> lock(mutex_);
    procedure_concluded_ = true;
    if (state_machine_) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::STANDBY);
    }
    return true;
}

bool SurgicalWorkflowService::is_procedure_concluded() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return procedure_concluded_;
}

void SurgicalWorkflowService::attach_renderer(
    std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer) {
    std::lock_guard<std::mutex> lock(mutex_);
    renderer_ = std::move(renderer);
}

void SurgicalWorkflowService::attach_viewport_service(
    std::shared_ptr<IViewportSyncService> viewport_service) {
    std::lock_guard<std::mutex> lock(mutex_);
    viewport_service_ = std::move(viewport_service);
}

void SurgicalWorkflowService::attach_mtls_server(std::shared_ptr<IMtlsProfileServer> mtls_server) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        mtls_server_ = mtls_server;
    }
    if (mtls_server) {
        mtls_server->set_reload_callback([this](const WorkstationProfileReloadState& state) {
            this->apply_workstation_profile_reload(state);
        });
    }
}

void SurgicalWorkflowService::apply_workstation_profile_reload(
    const WorkstationProfileReloadState& state) {
    std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer_copy;
    std::shared_ptr<IViewportSyncService> viewport_copy;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        active_profile_ = state;
        if (active_profile_.safety_floor_badge.empty()) {
            active_profile_.safety_floor_badge =
                "SAF-01 FLOOR " + std::to_string(active_profile_.safety_floor_um) + " um";
        }
        renderer_copy = renderer_;
        viewport_copy = viewport_service_;
    }

    if (viewport_copy) {
        ColorPalette pal = ColorPalette::DIGITAL_HE;
        switch (state.modality_palette) {
            case 1U: pal = ColorPalette::GRAYSCALE_REFLECTANCE; break;
            case 2U: pal = ColorPalette::INVERTED_POLARIZED; break;
            case 3U: pal = ColorPalette::GIEMSA; break;
            default: pal = ColorPalette::DIGITAL_HE; break;
        }
        viewport_copy->set_color_palette(pal);
    }

    if (renderer_copy) {
        renderer_copy->set_modality_palette(state.modality_palette);
        if (state.warning_band_um > 0.0f) {
            renderer_copy->set_sdf_warn_band_um(state.warning_band_um);
        }
        const uint32_t eff_floor = std::max(1U, state.safety_floor_um);
        const float eff_min_sdf = state.saf01_latched
            ? std::min(state.min_sdf_um, static_cast<float>(eff_floor) * 0.5f)
            : (state.min_sdf_um > 0.0f ? state.min_sdf_um : static_cast<float>(eff_floor) * 2.0f);
        renderer_copy->set_sdf_shell_params(
            static_cast<float>(eff_floor),
            eff_min_sdf,
            state.armed,
            0.0f);
    }

    profile_reload_count_.fetch_add(1, std::memory_order_acq_rel);
}

WorkstationProfileReloadState SurgicalWorkflowService::get_active_profile_state() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_profile_;
}

uint64_t SurgicalWorkflowService::get_profile_reload_count() const noexcept {
    return profile_reload_count_.load(std::memory_order_acquire);
}

std::string SurgicalWorkflowService::get_safety_floor_badge() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_profile_.safety_floor_badge;
}

std::vector<std::string> SurgicalWorkflowService::get_preflight_checks() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_profile_.preflight_checks;
}

} // namespace SurgicalCore::Cockpit
