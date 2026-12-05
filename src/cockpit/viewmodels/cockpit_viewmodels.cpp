#include "cockpit_viewmodels.hpp"

namespace SurgicalCore::Cockpit {

// ViewportViewModel
ViewportViewModel::ViewportViewModel(std::shared_ptr<IViewportSyncService> sync_service)
    : sync_service_(std::move(sync_service)) {}

void ViewportViewModel::set_crosshair(float x_mm, float y_mm, float z_mm) {
    if (sync_service_) {
        sync_service_->set_crosshair_position({x_mm, y_mm, z_mm});
    }
}

Point3D ViewportViewModel::get_crosshair() const {
    if (sync_service_) {
        return sync_service_->get_crosshair_position();
    }
    return Point3D{};
}

void ViewportViewModel::set_slice_depth(float depth_mm) {
    if (sync_service_) {
        sync_service_->set_slice_depth(depth_mm);
    }
}

float ViewportViewModel::get_slice_depth() const {
    if (sync_service_) {
        return sync_service_->get_slice_depth();
    }
    return 0.5f;
}

void ViewportViewModel::set_palette(ColorPalette palette) {
    if (sync_service_) {
        sync_service_->set_color_palette(palette);
    }
}

ColorPalette ViewportViewModel::get_palette() const {
    if (sync_service_) {
        return sync_service_->get_color_palette();
    }
    return ColorPalette::DIGITAL_HE;
}

// MarginEditorViewModel
MarginEditorViewModel::MarginEditorViewModel(std::shared_ptr<IMarginEditService> edit_service)
    : edit_service_(std::move(edit_service)) {}

void MarginEditorViewModel::set_tool_mode(StylusToolMode mode) {
    current_mode_ = mode;
}

StylusToolMode MarginEditorViewModel::get_tool_mode() const noexcept {
    return current_mode_;
}

bool MarginEditorViewModel::on_stylus_event(const StylusEvent& event) {
    if (edit_service_) {
        return edit_service_->process_stylus_event(event);
    }
    return false;
}

void MarginEditorViewModel::expand_safety_margin(float extra_margin_mm) {
    if (edit_service_) {
        edit_service_->expand_margin_cuff(extra_margin_mm);
    }
}

bool MarginEditorViewModel::is_floor_violated() const noexcept {
    if (edit_service_) {
        return edit_service_->is_floor_constraint_violated();
    }
    return false;
}

float MarginEditorViewModel::get_margin_area_mm2() const noexcept {
    if (edit_service_) {
        return edit_service_->calculate_margin_area_mm2();
    }
    return 0.0f;
}

// SafetyHUDViewModel
SafetyHUDViewModel::SafetyHUDViewModel(std::shared_ptr<ISafetyMonitorService> safety_service)
    : safety_service_(std::move(safety_service)) {}

SafetyHUDState SafetyHUDViewModel::get_hud_state() const {
    if (safety_service_) {
        return safety_service_->get_hud_state();
    }
    return SafetyHUDState{};
}

void SafetyHUDViewModel::set_foot_pedal(bool pressed) {
    if (safety_service_) {
        safety_service_->set_foot_pedal(pressed);
    }
}

void SafetyHUDViewModel::trigger_estop(const char* reason) {
    if (safety_service_) {
        safety_service_->trigger_estop(reason);
    }
}

bool SafetyHUDViewModel::reset_fault() {
    if (safety_service_) {
        return safety_service_->reset_fault();
    }
    return false;
}

// SurgicalWorkflowViewModel
SurgicalWorkflowViewModel::SurgicalWorkflowViewModel(
    std::shared_ptr<ISurgicalWorkflowService> workflow_service,
    std::shared_ptr<IPatientWorklistService> worklist_service,
    std::shared_ptr<ICryptographicAuthService> auth_service)
    : workflow_service_(std::move(workflow_service)),
      worklist_service_(std::move(worklist_service)),
      auth_service_(std::move(auth_service)) {}

bool SurgicalWorkflowViewModel::badge_in(const std::string& badge_id) {
    if (!auth_service_) return false;
    SurgeonCredentials creds{};
    if (auth_service_->authenticate_badge(badge_id, creds)) {
        if (workflow_service_) {
            PatientRecord dummy_patient{};
            workflow_service_->start_session(dummy_patient, creds);
        }
        return true;
    }
    return false;
}

bool SurgicalWorkflowViewModel::select_patient(const std::string& patient_id) {
    if (!worklist_service_ || !workflow_service_) return false;
    PatientRecord p{};
    if (worklist_service_->select_patient(patient_id, p)) {
        auto surgeon = workflow_service_->get_active_surgeon();
        workflow_service_->start_session(p, surgeon);
        return true;
    }
    return false;
}

bool SurgicalWorkflowViewModel::run_preflight_checks() {
    if (workflow_service_) {
        return workflow_service_->run_preflight_checks();
    }
    return false;
}

bool SurgicalWorkflowViewModel::is_preflight_passed() const noexcept {
    if (workflow_service_) {
        return workflow_service_->is_preflight_passed();
    }
    return false;
}

uint32_t SurgicalWorkflowViewModel::get_current_stage() const noexcept {
    if (workflow_service_) {
        return workflow_service_->get_current_stage_index();
    }
    return 1;
}

StageClearanceMetrics SurgicalWorkflowViewModel::get_metrics() const {
    if (workflow_service_) {
        return workflow_service_->get_stage_metrics();
    }
    return StageClearanceMetrics{};
}

bool SurgicalWorkflowViewModel::authorize_plan(const std::string& pin) {
    if (!auth_service_ || !workflow_service_) return false;
    auto surgeon = workflow_service_->get_active_surgeon();
    SurgeonCredentials verified{};
    if (auth_service_->authenticate_pin(surgeon.surgeon_id, pin, verified)) {
        std::string token = auth_service_->generate_authorization_token(surgeon.surgeon_id, "PLAN_STAGE_" + std::to_string(get_current_stage()));
        return workflow_service_->authorize_ablation_plan(token);
    }
    return false;
}

bool SurgicalWorkflowViewModel::is_plan_authorized() const noexcept {
    if (workflow_service_) {
        return workflow_service_->is_ablation_authorized();
    }
    return false;
}

bool SurgicalWorkflowViewModel::start_ablation() {
    if (workflow_service_) {
        return workflow_service_->execute_stage_ablation();
    }
    return false;
}

StageClearanceMetrics SurgicalWorkflowViewModel::verify_rescan() {
    if (workflow_service_) {
        return workflow_service_->verify_stage_clearance();
    }
    return StageClearanceMetrics{};
}

bool SurgicalWorkflowViewModel::advance_stage() {
    if (workflow_service_) {
        return workflow_service_->advance_to_next_stage();
    }
    return false;
}

bool SurgicalWorkflowViewModel::conclude() {
    if (workflow_service_) {
        return workflow_service_->conclude_procedure();
    }
    return false;
}

bool SurgicalWorkflowViewModel::is_concluded() const noexcept {
    if (workflow_service_) {
        return workflow_service_->is_procedure_concluded();
    }
    return false;
}

// AIMarginHUDViewModel
AIMarginHUDViewModel::AIMarginHUDViewModel(std::shared_ptr<IAIMarginService> margin_service)
    : margin_service_(std::move(margin_service)) {}

AIMarginHUDState AIMarginHUDViewModel::get_margin_hud_state() const {
    if (margin_service_) {
        return margin_service_->get_margin_hud_state();
    }
    return AIMarginHUDState{};
}

bool AIMarginHUDViewModel::trigger_optical_sweep(uint32_t slice_count) {
    if (margin_service_) {
        return margin_service_->simulate_optical_sweep(slice_count);
    }
    return false;
}

void AIMarginHUDViewModel::toggle_audio_alert() {
    if (margin_service_) {
        bool current = margin_service_->is_audio_alert_enabled();
        margin_service_->set_audio_alert_enabled(!current);
    }
}

bool AIMarginHUDViewModel::is_audio_alert_enabled() const noexcept {
    return margin_service_ ? margin_service_->is_audio_alert_enabled() : false;
}

} // namespace SurgicalCore::Cockpit

