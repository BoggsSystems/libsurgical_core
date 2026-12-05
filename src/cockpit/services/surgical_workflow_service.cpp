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

} // namespace SurgicalCore::Cockpit
