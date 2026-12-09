#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <array>
#include <memory>

namespace SurgicalCore::Cockpit {

// Viewport layout identifier
enum class ViewportId : uint8_t {
    VIEW_3D_PERSPECTIVE = 0,   // Raymarched SVO volume with Digital H&E
    VIEW_EN_FACE_XY = 1,       // Horizontal optical section (en-face optical slice)
    VIEW_B_SCAN_XZ = 2,        // Vertical depth cut (tumor deep invasion)
    VIEW_B_SCAN_YZ = 3         // Orthogonal lateral depth cut
};

// Digital H&E transfer function palette
enum class ColorPalette : uint8_t {
    DIGITAL_HE = 0,            // Pink collagen / deep purple tumor nuclei
    GIEMSA = 1,                // High contrast dark blue nuclei
    INVERTED_POLARIZED = 2,    // Highlighting collagen birefringence
    GRAYSCALE_REFLECTANCE = 3  // Raw optical backscatter
};

// 3D Point in physical millimeters
struct Point3D {
    float x_mm{0.0f};
    float y_mm{0.0f};
    float z_mm{0.0f};
};

// Viewport configuration for 4-way MPR display
struct ViewportConfig {
    ViewportId id{ViewportId::VIEW_3D_PERSPECTIVE};
    Point3D crosshair_pos_mm{0.0f, 0.0f, 0.5f};
    float zoom_factor{1.0f};
    float pan_x_mm{0.0f};
    float pan_y_mm{0.0f};
    float slice_depth_mm{0.5f};
    ColorPalette palette{ColorPalette::DIGITAL_HE};
    bool show_margin_overlay{true};
    bool show_ablation_craters{true};
};

// Active touch / stylus input event
enum class StylusAction : uint8_t {
    HOVER = 0,
    TOUCH_DOWN = 1,
    DRAG = 2,
    TOUCH_UP = 3
};

enum class StylusToolMode : uint8_t {
    INSPECT_NAVIGATE = 0,
    MARGIN_PUSH_PULL = 1,
    EXCLUDE_ANATOMY = 2
};

struct StylusEvent {
    StylusAction action{StylusAction::HOVER};
    StylusToolMode tool{StylusToolMode::INSPECT_NAVIGATE};
    ViewportId target_viewport{ViewportId::VIEW_EN_FACE_XY};
    float screen_x{0.0f};      // Normalized 0.0 to 1.0
    float screen_y{0.0f};
    float pressure{0.5f};      // 0.0 to 1.0 stylus pressure
    Point3D hit_world_mm{};    // Projected 3D coordinate on tissue
};

// Patient record from hospital worklist
struct PatientRecord {
    std::string patient_id;
    std::string full_name;
    std::string anatomical_location; // e.g., "Target Site A (Primary Margin)"
    std::string presumptive_diagnosis; // e.g., "Focal High-Grade Neoplasm"
    uint32_t scheduled_stages{1};
};

// Clinical stage clearance summary
struct StageClearanceMetrics {
    uint32_t stage_index{1};
    float total_lesion_area_mm2{0.0f};
    float residual_tumor_volume_mm3{0.0f};
    float margin_clearance_percent{0.0f}; // 0.0 to 100.0%
    float max_depth_mm{0.0f};
    bool is_margin_negative{false};       // True if clearance >= 99.5%
};

// Safety HUD overlay metrics
enum class AlertLevel : uint8_t {
    GREEN_SAFE = 0,
    YELLOW_WARNING = 1,
    RED_TRIPPED = 2
};

struct SafetyHUDState {
    std::string state_text{"STANDBY"};
    AlertLevel alert_level{AlertLevel::GREEN_SAFE};
    float watchdog_displacement_um{0.0f};
    bool is_foot_pedal_pressed{false};
    bool is_smoke_evac_active{true};
    float smoke_evac_flow_l_min{28.5f};
    bool is_laser_armed{false};
    bool is_laser_firing{false};
};

// Surgeon credentials for badge-in
struct SurgeonCredentials {
    std::string surgeon_id;
    std::string display_name;
    std::string role;          // "Attending Surgeon", "Fellow", etc.
    std::string badge_token;
    bool is_authenticated{false};
};

// Real-Time AI Margin HUD Overlay State
struct AIMarginHUDState {
    float minimal_clearance_um{50.0f};
    std::string closest_clock_position{"12:00"};
    std::array<float, 12> sector_clearance_um{50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f};
    std::array<bool, 12> sector_cleared{true, true, true, true, true, true, true, true, true, true, true, true};
    std::array<bool, 12> sector_amber_warning{false, false, false, false, false, false, false, false, false, false, false, false};
    bool has_amber_alert{false};
    uint32_t mesh_vertex_count{0};
    uint32_t mesh_triangle_count{0};
    double ai_inference_latency_ms{0.0};
    bool is_streaming_active{false};
    bool audio_alert_enabled{true};
    std::string last_alert_summary{"ALL MARGINS CLEARED (> 20 µm)"};
};

// Dynamic hot-reload state decoded from signed WorkstationProfilePacket v2.0 over :8443 mTLS
struct WorkstationProfileReloadState {
    bool        profile_deployed{false};
    bool        armed{false};
    bool        saf01_latched{false};
    std::string profile_id;
    std::string indication_id;
    std::string display_name;
    std::string badge;
    std::string specialty;
    std::string schema_version{"2.0.0"};
    std::string modality_label;
    uint32_t    modality_palette{0};
    uint32_t    safety_floor_um{150};
    float       min_sdf_um{1000.0f};
    float       warning_band_um{300.0f};
    uint32_t    max_motion_um{80};
    std::vector<std::string> preflight_checks;
    std::string safety_floor_badge;
    std::string onnx_sha256;
    std::string client_cn;
    std::string raw_profile_json;
};

} // namespace SurgicalCore::Cockpit

