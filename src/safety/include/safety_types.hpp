#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <array>
#include <chrono>

namespace SurgicalCore::Safety {

// IEC 62304 Class C Medical Device Surgical State Machine
enum class SurgicalState : uint8_t {
    STANDBY = 0,            // System initialized, laser disabled, shutter safe
    PLANNING = 1,           // Scanning and AI 3D margin analysis active; ablation locked
    ARMED_READY = 2,        // Surgeon cryptographic sign-off valid, interlocks green, awaiting pedal
    ACTIVE_ABLATION = 3,    // Foot pedal engaged, galvo trajectory streaming, 120 Hz watchdog active
    PAUSED_VERIFY = 4,      // Intermediate margin verification / crater rescan
    INTERLOCK_TRIPPED = 5,  // Recoverable trip (motion >0.1mm, pedal released, smoke evac low)
    ESTOP_FAULT = 6,        // Non-recoverable latch (physical E-stop button, fiber break)
    VETO_LOCKED_OUT = 7     // Pre-ablation clinical/pathology veto (e.g. invasive disease)
};

[[nodiscard]] inline constexpr const char* surgical_state_to_string(SurgicalState state) noexcept {
    switch (state) {
        case SurgicalState::STANDBY: return "STANDBY";
        case SurgicalState::PLANNING: return "PLANNING";
        case SurgicalState::ARMED_READY: return "ARMED_READY";
        case SurgicalState::ACTIVE_ABLATION: return "ACTIVE_ABLATION";
        case SurgicalState::PAUSED_VERIFY: return "PAUSED_VERIFY";
        case SurgicalState::INTERLOCK_TRIPPED: return "INTERLOCK_TRIPPED";
        case SurgicalState::ESTOP_FAULT: return "ESTOP_FAULT";
        case SurgicalState::VETO_LOCKED_OUT: return "VETO_LOCKED_OUT";
        default: return "UNKNOWN";
    }
}

// Hardware & Algorithmic Interlock Sources
enum class InterlockSource : uint8_t {
    NONE = 0,
    E_STOP_BUTTON = 1,
    MOTION_WATCHDOG_DISPLACEMENT = 2,
    FOOT_PEDAL_RELEASE = 3,
    OPTICAL_FIBER_BREAK = 4,
    SMOKE_EVAC_FLOW_LOW = 5,
    FPGA_HEARTBEAT_TIMEOUT = 6,
    GALVO_POSITION_ERROR = 7,
    INDICATION_CUSTOM_INTERLOCK = 8
};

[[nodiscard]] inline constexpr const char* interlock_source_to_string(InterlockSource src) noexcept {
    switch (src) {
        case InterlockSource::NONE: return "NONE";
        case InterlockSource::E_STOP_BUTTON: return "E_STOP_BUTTON";
        case InterlockSource::MOTION_WATCHDOG_DISPLACEMENT: return "MOTION_WATCHDOG_DISPLACEMENT";
        case InterlockSource::FOOT_PEDAL_RELEASE: return "FOOT_PEDAL_RELEASE";
        case InterlockSource::OPTICAL_FIBER_BREAK: return "OPTICAL_FIBER_BREAK";
        case InterlockSource::SMOKE_EVAC_FLOW_LOW: return "SMOKE_EVAC_FLOW_LOW";
        case InterlockSource::FPGA_HEARTBEAT_TIMEOUT: return "FPGA_HEARTBEAT_TIMEOUT";
        case InterlockSource::GALVO_POSITION_ERROR: return "GALVO_POSITION_ERROR";
        case InterlockSource::INDICATION_CUSTOM_INTERLOCK: return "INDICATION_CUSTOM_INTERLOCK";
        default: return "UNKNOWN";
    }
}

// 3D Tracking Pose for Motion Watchdog
struct TrackingPose {
    uint64_t timestamp_ns{0};
    float x_mm{0.0f};
    float y_mm{0.0f};
    float z_mm{0.0f};
    float confidence{1.0f};
};

// Safety Trip Record
struct SafetyTripRecord {
    uint64_t timestamp_ns{0};
    InterlockSource source{InterlockSource::NONE};
    SurgicalState state_at_trip{SurgicalState::STANDBY};
    float displacement_mm{0.0f};
    float response_latency_us{0.0f};
    uint16_t custom_code{0};
    char message[128]{0};
};

// Cryptographic Surgeon Authorization Token
struct SurgeonAuthorization {
    std::string surgeon_id;
    std::string plan_hash_sha256;
    std::array<uint8_t, 32> signature{};
    std::vector<uint8_t> cryptographic_signature; // DER-encoded ECDSA P-256 signature
    std::string signer_public_key_pem;            // Optional PEM-encoded public key
    uint64_t timestamp_ns{0};
    bool is_valid{false};
};

// Motion Watchdog Limits
struct MotionLimits {
    float max_displacement_mm{0.100f};             // Uncompensated residual error ceiling (HAZ-001)
    float max_velocity_mm_s{15.0f};                // Maximum allowable uncompensated velocity
    float min_confidence{0.70f};                   // Minimal acceptable stereo tracking confidence
    uint32_t max_consecutive_drops{2};             // Tolerable missed tracking frames before trip
    bool enable_active_tracking_compensation{false}; // Closed-loop XY2-100 galvo motion tracking
    float active_tracking_capture_mm{0.250f};      // +/- 250 um optical servo capture envelope
    float tracking_slew_rate_mm_s{1.20f};          // Smooth physiological tracking slew (breath/pulse)
    float tracking_servo_gain{0.94f};              // Closed-loop servo gain per 120 Hz frame
};

} // namespace SurgicalCore::Safety
