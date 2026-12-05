#include "fault_injection_harness.hpp"
#include <thread>
#include <chrono>

namespace SurgicalCore::Safety {

FaultInjectionHarness::FaultInjectionHarness(
    std::shared_ptr<IMotionWatchdog> watchdog,
    std::shared_ptr<IIEC62304StateMachine> state_machine,
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus)
    : watchdog_(std::move(watchdog)),
      state_machine_(std::move(state_machine)),
      fpga_bus_(std::move(fpga_bus)) {}

FaultInjectionResult FaultInjectionHarness::inject_motion_displacement(
    float displacement_x_mm, float displacement_y_mm, float displacement_z_mm) {
    FaultInjectionResult res{};
    if (!watchdog_) return res;

    auto ref = watchdog_->get_reference_pose();
    TrackingPose moved_pose{};
    moved_pose.timestamp_ns = ref.timestamp_ns + 8'333'333ULL; // 120 Hz next frame
    moved_pose.x_mm = ref.x_mm + displacement_x_mm;
    moved_pose.y_mm = ref.y_mm + displacement_y_mm;
    moved_pose.z_mm = ref.z_mm + displacement_z_mm;
    moved_pose.confidence = 0.98f;

    const auto t0 = std::chrono::steady_clock::now();
    bool passed = watchdog_->evaluate_pose(moved_pose);
    const auto t1 = std::chrono::steady_clock::now();

    res.detection_latency_us = std::chrono::duration<float, std::micro>(t1 - t0).count();
    res.trip_succeeded = !passed && watchdog_->is_tripped();
    
    if (res.trip_succeeded) {
        auto trip = watchdog_->get_last_trip();
        res.detected_source = trip.source;
    }
    if (state_machine_) {
        res.resulting_state = state_machine_->get_current_state();
    }
    return res;
}

FaultInjectionResult FaultInjectionHarness::inject_foot_pedal_release() {
    FaultInjectionResult res{};
    if (!state_machine_) return res;

    const auto t0 = std::chrono::steady_clock::now();
    state_machine_->set_foot_pedal_pressed(false);
    const auto t1 = std::chrono::steady_clock::now();

    res.detection_latency_us = std::chrono::duration<float, std::micro>(t1 - t0).count();
    res.resulting_state = state_machine_->get_current_state();
    res.trip_succeeded = (res.resulting_state == SurgicalState::INTERLOCK_TRIPPED);
    res.detected_source = InterlockSource::FOOT_PEDAL_RELEASE;
    return res;
}

FaultInjectionResult FaultInjectionHarness::inject_estop_button() {
    FaultInjectionResult res{};
    if (!state_machine_) return res;

    const auto t0 = std::chrono::steady_clock::now();
    state_machine_->trigger_estop("PHYSICAL_ESTOP_MUSHROOM_INJECTED");
    const auto t1 = std::chrono::steady_clock::now();

    res.detection_latency_us = std::chrono::duration<float, std::micro>(t1 - t0).count();
    res.resulting_state = state_machine_->get_current_state();
    res.trip_succeeded = (res.resulting_state == SurgicalState::ESTOP_FAULT);
    res.detected_source = InterlockSource::E_STOP_BUTTON;
    return res;
}

FaultInjectionResult FaultInjectionHarness::inject_fiber_break() {
    FaultInjectionResult res{};
    if (!state_machine_) return res;

    const auto t0 = std::chrono::steady_clock::now();
    state_machine_->trip_interlock(InterlockSource::OPTICAL_FIBER_BREAK, "DELIVERY_FIBER_CONTINUITY_BROKEN");
    const auto t1 = std::chrono::steady_clock::now();

    res.detection_latency_us = std::chrono::duration<float, std::micro>(t1 - t0).count();
    res.resulting_state = state_machine_->get_current_state();
    res.trip_succeeded = (res.resulting_state == SurgicalState::INTERLOCK_TRIPPED);
    res.detected_source = InterlockSource::OPTICAL_FIBER_BREAK;
    return res;
}

FaultInjectionResult FaultInjectionHarness::inject_heartbeat_timeout(uint32_t wait_ms) {
    FaultInjectionResult res{};
    if (!fpga_bus_) return res;

    const auto t0 = std::chrono::steady_clock::now();
    // Sleep without feeding watchdog
    std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
    const auto t1 = std::chrono::steady_clock::now();

    res.detection_latency_us = std::chrono::duration<float, std::micro>(t1 - t0).count();
    auto status = fpga_bus_->get_interlock_status();
    res.trip_succeeded = !status.is_cleared;
    res.detected_source = InterlockSource::FPGA_HEARTBEAT_TIMEOUT;
    if (state_machine_) {
        res.resulting_state = state_machine_->get_current_state();
    }
    return res;
}

} // namespace SurgicalCore::Safety
