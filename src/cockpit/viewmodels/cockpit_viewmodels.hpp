#pragma once

#include "cockpit_types.hpp"
#include "cockpit_services.hpp"
#include <memory>

namespace SurgicalCore::Cockpit {

// ViewportViewModel
class ViewportViewModel {
public:
    explicit ViewportViewModel(std::shared_ptr<IViewportSyncService> sync_service);

    void set_crosshair(float x_mm, float y_mm, float z_mm);
    [[nodiscard]] Point3D get_crosshair() const;

    void set_slice_depth(float depth_mm);
    [[nodiscard]] float get_slice_depth() const;

    void set_palette(ColorPalette palette);
    [[nodiscard]] ColorPalette get_palette() const;

private:
    std::shared_ptr<IViewportSyncService> sync_service_;
};

// MarginEditorViewModel
class MarginEditorViewModel {
public:
    explicit MarginEditorViewModel(std::shared_ptr<IMarginEditService> edit_service);

    void set_tool_mode(StylusToolMode mode);
    [[nodiscard]] StylusToolMode get_tool_mode() const noexcept;

    // Dispatches stylus event command to edit service
    bool on_stylus_event(const StylusEvent& event);

    void expand_safety_margin(float extra_margin_mm);

    [[nodiscard]] bool is_floor_violated() const noexcept;
    [[nodiscard]] float get_margin_area_mm2() const noexcept;

private:
    std::shared_ptr<IMarginEditService> edit_service_;
    StylusToolMode current_mode_{StylusToolMode::INSPECT_NAVIGATE};
};

// SafetyHUDViewModel
class SafetyHUDViewModel {
public:
    explicit SafetyHUDViewModel(std::shared_ptr<ISafetyMonitorService> safety_service);

    [[nodiscard]] SafetyHUDState get_hud_state() const;
    void set_foot_pedal(bool pressed);
    void trigger_estop(const char* reason = "EMERGENCY_BUTTON");
    bool reset_fault();

private:
    std::shared_ptr<ISafetyMonitorService> safety_service_;
};

// SurgicalWorkflowViewModel
class SurgicalWorkflowViewModel {
public:
    SurgicalWorkflowViewModel(
        std::shared_ptr<ISurgicalWorkflowService> workflow_service,
        std::shared_ptr<IPatientWorklistService> worklist_service,
        std::shared_ptr<ICryptographicAuthService> auth_service);

    bool badge_in(const std::string& badge_id);
    bool select_patient(const std::string& patient_id);

    bool run_preflight_checks();
    [[nodiscard]] bool is_preflight_passed() const noexcept;

    [[nodiscard]] uint32_t get_current_stage() const noexcept;
    [[nodiscard]] StageClearanceMetrics get_metrics() const;

    bool authorize_plan(const std::string& pin);
    [[nodiscard]] bool is_plan_authorized() const noexcept;

    bool start_ablation();
    StageClearanceMetrics verify_rescan();
    bool advance_stage();
    bool conclude();
    [[nodiscard]] bool is_concluded() const noexcept;

private:
    std::shared_ptr<ISurgicalWorkflowService> workflow_service_;
    std::shared_ptr<IPatientWorklistService> worklist_service_;
    std::shared_ptr<ICryptographicAuthService> auth_service_;
};

// AIMarginHUDViewModel
class AIMarginHUDViewModel {
public:
    explicit AIMarginHUDViewModel(std::shared_ptr<IAIMarginService> margin_service);

    [[nodiscard]] AIMarginHUDState get_margin_hud_state() const;
    bool trigger_optical_sweep(uint32_t slice_count = 64);
    void toggle_audio_alert();
    [[nodiscard]] bool is_audio_alert_enabled() const noexcept;

private:
    std::shared_ptr<IAIMarginService> margin_service_;
};

} // namespace SurgicalCore::Cockpit

