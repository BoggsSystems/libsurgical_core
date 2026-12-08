#pragma once

#include "safety_types.hpp"
#include "fpga_bus_interface.hpp"

#include <memory>
#include <functional>

namespace SurgicalCore::Safety {

// Fast callback invoked upon instantaneous safety trip (<50 microseconds budget)
using FastTripCallback = std::function<void(const SafetyTripRecord&)>;

// 120 Hz Motion Watchdog Interface
class IMotionWatchdog {
public:
    virtual ~IMotionWatchdog() = default;

    virtual void configure_limits(const MotionLimits& limits) = 0;
    [[nodiscard]] virtual MotionLimits get_limits() const noexcept = 0;

    // Sets calibrated reference baseline origin
    virtual void set_reference_pose(const TrackingPose& baseline) = 0;
    [[nodiscard]] virtual TrackingPose get_reference_pose() const noexcept = 0;

    // Evaluates 120 Hz tracking frame. Must execute deterministically without allocations.
    // Returns true if position is within safe boundary, false if tripped.
    virtual bool evaluate_pose(const TrackingPose& current_pose) = 0;

    [[nodiscard]] virtual bool is_tripped() const noexcept = 0;
    [[nodiscard]] virtual SafetyTripRecord get_last_trip() const noexcept = 0;
    virtual void reset_watchdog() = 0;

    // Telemetry for raw physiological motion vs. galvo-compensated residual error
    [[nodiscard]] virtual float get_raw_displacement_mm() const noexcept { return 0.0f; }
    [[nodiscard]] virtual float get_compensated_offset_mm() const noexcept { return 0.0f; }
    [[nodiscard]] virtual float get_residual_error_mm() const noexcept { return 0.0f; }

    // Registers high-priority hardware gate drop callback
    virtual void register_trip_callback(FastTripCallback cb) = 0;
};

// IEC 62304 State Controller Interface
class IIEC62304StateMachine {
public:
    virtual ~IIEC62304StateMachine() = default;

    [[nodiscard]] virtual SurgicalState get_current_state() const noexcept = 0;

    // State Transition Methods
    virtual bool transition_to(SurgicalState target_state) = 0;

    // Provisioning Guard (blocks STANDBY -> PLANNING until ECDSA packet verified)
    virtual void set_provisioned(bool provisioned) { (void)provisioned; }
    [[nodiscard]] virtual bool is_provisioned() const noexcept { return true; }

    // Surgeon Authorization for ARMED_READY
    virtual bool authorize_plan(const SurgeonAuthorization& auth) = 0;
    [[nodiscard]] virtual bool is_plan_authorized() const noexcept = 0;

    // Hardware Interlock Signals
    virtual void set_foot_pedal_pressed(bool pressed) = 0;
    [[nodiscard]] virtual bool is_foot_pedal_pressed() const noexcept = 0;

    virtual void trip_interlock(InterlockSource source, const char* reason = nullptr) = 0;
    virtual bool reset_interlock() = 0;

    // Hardware E-Stop (Class C Non-Recoverable Latch)
    virtual void trigger_estop(const char* reason = "SURGEON_ESTOP_PRESSED") = 0;
    virtual bool clear_estop() = 0;

    // FPGA Watchdog Heartbeat
    virtual void feed_hardware_heartbeat() = 0;

    // Audit and Telemetry
    [[nodiscard]] virtual const std::vector<SafetyTripRecord>& get_trip_history() const noexcept = 0;
};

} // namespace SurgicalCore::Safety
