#pragma once

#include "cockpit_types.hpp"
#include "safety_types.hpp"
#include "renderer_types.hpp"
#include "segmentation_types.hpp"

#include <functional>
#include <memory>
#include <vector>

namespace SurgicalCore::Cockpit {

// 1. Multi-Planar Reconstruction (MPR) Viewport Synchronization Service
class IViewportSyncService {
public:
    virtual ~IViewportSyncService() = default;

    virtual void set_viewport_config(ViewportId id, const ViewportConfig& config) = 0;
    [[nodiscard]] virtual ViewportConfig get_viewport_config(ViewportId id) const = 0;

    // Synchronously updates crosshair cursor across 3D, En Face, and B-Scans
    virtual void set_crosshair_position(const Point3D& pos_mm) = 0;
    [[nodiscard]] virtual Point3D get_crosshair_position() const noexcept = 0;

    // Adjusts optical cutting depth (En Face slice)
    virtual void set_slice_depth(float depth_mm) = 0;
    [[nodiscard]] virtual float get_slice_depth() const noexcept = 0;

    // Palette / Transfer function
    virtual void set_color_palette(ColorPalette palette) = 0;
    [[nodiscard]] virtual ColorPalette get_color_palette() const noexcept = 0;
};

// 2. Stylus Margin Manipulation Service (Enforces Inviolable Tumor Floor Constraint)
class IMarginEditService {
public:
    virtual ~IMarginEditService() = default;

    // Sets baseline AI margin mesh and tumor boundary floor
    virtual void set_baseline_margin(const SurgicalCore::AI::MarginMesh& mesh) = 0;
    [[nodiscard]] virtual SurgicalCore::AI::MarginMesh get_active_margin() const = 0;

    // Processes stylus touch events
    // Returns true if edit was accepted; false if rejected by safety floor constraint
    virtual bool process_stylus_event(const StylusEvent& event) = 0;

    // Uniformly expands safety cuff (+0.5 mm clinical margin)
    virtual void expand_margin_cuff(float extra_margin_mm) = 0;

    // Query whether current proposed margin intersects tumor floor
    [[nodiscard]] virtual bool is_floor_constraint_violated() const noexcept = 0;

    // Total margin surface area (mm2)
    [[nodiscard]] virtual float calculate_margin_area_mm2() const noexcept = 0;
};

// 3. Safety Monitor Service (Bridges Class C Watchdog to UI Thread)
class ISafetyMonitorService {
public:
    virtual ~ISafetyMonitorService() = default;

    // Fetches thread-safe snapshot of surgical state, watchdog displacement, and interlocks
    [[nodiscard]] virtual SafetyHUDState get_hud_state() const = 0;

    // Registers reactive callback for asynchronous state changes (e.g. motion trip)
    using StateChangedCallback = std::function<void(const SafetyHUDState&)>;
    virtual void register_state_callback(StateChangedCallback cb) = 0;

    // Updates physical foot pedal state from cockpit UI simulation
    virtual void set_foot_pedal(bool pressed) = 0;

    // Triggers emergency stop
    virtual void trigger_estop(const char* reason) = 0;
    virtual bool reset_fault() = 0;
};

// 4. Clinical Surgical Workflow Service
class ISurgicalWorkflowService {
public:
    virtual ~ISurgicalWorkflowService() = default;

    virtual void start_session(const PatientRecord& patient, const SurgeonCredentials& surgeon) = 0;
    [[nodiscard]] virtual PatientRecord get_active_patient() const = 0;
    [[nodiscard]] virtual SurgeonCredentials get_active_surgeon() const = 0;

    // Automated pre-flight hardware self-test
    virtual bool run_preflight_checks() = 0;
    [[nodiscard]] virtual bool is_preflight_passed() const noexcept = 0;

    // Resection stage progression
    virtual uint32_t get_current_stage_index() const noexcept = 0;
    virtual StageClearanceMetrics get_stage_metrics() const = 0;

    // Authorizes ablation plan with cryptographic token
    virtual bool authorize_ablation_plan(const std::string& pin_or_token) = 0;
    [[nodiscard]] virtual bool is_ablation_authorized() const noexcept = 0;

    // Executes stage ablation
    virtual bool execute_stage_ablation() = 0;

    // Post-ablation rescan & margin verification
    virtual StageClearanceMetrics verify_stage_clearance() = 0;

    // Concludes procedure or advances to Stage N+1
    virtual bool advance_to_next_stage() = 0;
    virtual bool conclude_procedure() = 0;
    [[nodiscard]] virtual bool is_procedure_concluded() const noexcept = 0;

    // WorkstationProfilePacket v2.0 live hot-reload support (modality, UI badges, 3D d_SDF shells)
    virtual void apply_workstation_profile_reload(const WorkstationProfileReloadState& /*state*/) {}
    [[nodiscard]] virtual WorkstationProfileReloadState get_active_profile_state() const { return {}; }
    [[nodiscard]] virtual uint64_t get_profile_reload_count() const noexcept { return 0; }
    [[nodiscard]] virtual std::string get_safety_floor_badge() const { return {}; }
    [[nodiscard]] virtual std::vector<std::string> get_preflight_checks() const { return {}; }
};

// Abstract interface for embedded :8443 TLS 1.3 mTLS Cockpit Profile Server
class IMtlsProfileServer {
public:
    using ProfileReloadCallback = std::function<void(const WorkstationProfileReloadState&)>;
    virtual ~IMtlsProfileServer() = default;

    virtual bool start(
        const std::string& pki_dir,
        uint16_t port,
        std::string& out_error,
        const std::string& bind_address = "127.0.0.1") = 0;
    virtual void stop() noexcept = 0;

    [[nodiscard]] virtual bool is_running() const noexcept = 0;
    [[nodiscard]] virtual uint16_t bound_port() const noexcept = 0;
    [[nodiscard]] virtual uint64_t reload_count() const noexcept = 0;
    virtual void set_reload_callback(ProfileReloadCallback cb) = 0;
};

// 5. Patient Worklist Service
class IPatientWorklistService {
public:
    virtual ~IPatientWorklistService() = default;

    virtual std::vector<PatientRecord> get_scheduled_worklist() = 0;
    virtual bool select_patient(const std::string& patient_id, PatientRecord& out_patient) = 0;
    virtual bool export_dicom_summary(
        const std::string& /*patient_id*/,
        const std::string& /*full_name*/,
        const std::string& /*anatomical_location*/,
        uint32_t /*stage_index*/,
        float /*margin_clearance_percent*/,
        float /*residual_tumor_volume*/,
        std::string& /*out_instance_id*/) {
        return false;
    }
};

// 6. Cryptographic Authentication Service
class ICryptographicAuthService {
public:
    virtual ~ICryptographicAuthService() = default;

    virtual bool authenticate_badge(const std::string& badge_id, SurgeonCredentials& out_surgeon) = 0;
    virtual bool authenticate_pin(const std::string& surgeon_id, const std::string& pin, SurgeonCredentials& out_surgeon) = 0;
    virtual std::string generate_authorization_token(const std::string& surgeon_id, const std::string& plan_hash) = 0;
};

// 7. Live AI Margin Streaming Service
class IAIMarginService {
public:
    virtual ~IAIMarginService() = default;

    virtual bool start_streaming() = 0;
    virtual void stop_streaming() = 0;
    [[nodiscard]] virtual bool is_streaming() const noexcept = 0;

    // Simulate an optical probe sweep with incoming B-scans
    virtual bool simulate_optical_sweep(uint32_t slice_count = 64) = 0;

    // Retrieve active margin HUD state
    [[nodiscard]] virtual AIMarginHUDState get_margin_hud_state() const = 0;

    // Toggle audio alert cues
    virtual void set_audio_alert_enabled(bool enabled) = 0;
    [[nodiscard]] virtual bool is_audio_alert_enabled() const noexcept = 0;
};

} // namespace SurgicalCore::Cockpit

