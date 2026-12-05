#include "benchmark_harnesses.hpp"
#include "safety_factory.hpp"
#include "virtual_fpga_bus.hpp"
#include <chrono>

namespace SurgicalCore::Benchmark {

HILSafetySimulator::HILSafetySimulator() = default;

HILSafetyMetrics HILSafetySimulator::run_safety_trip_benchmark(float displacement_um) {
    HILSafetyMetrics metrics{};
    metrics.injected_displacement_um = displacement_um;

    auto fpga_bus = std::make_shared<SurgicalCore::HAL::VirtualFPGABus>();
    auto sm = SurgicalCore::Safety::SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SurgicalCore::Safety::SafetyFactory::create_motion_watchdog();

    // Wire watchdog fast trip callback to FPGA shutter & state machine
    watchdog->register_trip_callback([&](const SurgicalCore::Safety::SafetyTripRecord& rec) {
        sm->trip_interlock(rec.source, rec.message);
    });

    // Advance to ACTIVE_ABLATION
    sm->transition_to(SurgicalCore::Safety::SurgicalState::PLANNING);
    SurgicalCore::Safety::SurgeonAuthorization auth{};
    auth.surgeon_id = "DR_BENCHMARK";
    auth.plan_hash_sha256 = "HASH_BENCH";
    auth.is_valid = true;
    sm->authorize_plan(auth);
    sm->transition_to(SurgicalCore::Safety::SurgicalState::ARMED_READY);
    sm->set_foot_pedal_pressed(true);
    sm->transition_to(SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION);

    // Setup baseline 120 Hz tracking pose
    SurgicalCore::Safety::TrackingPose baseline{};
    baseline.timestamp_ns = 1'000'000'000ULL;
    baseline.z_mm = 150.0f;
    baseline.confidence = 1.0f;
    watchdog->set_reference_pose(baseline);

    // Stream 20 kHz galvo commands
    for (int i = 0; i < 20; ++i) {
        SurgicalCore::HAL::GalvoCommand cmd{};
        cmd.x_um = static_cast<float>(i * 50);
        cmd.y_um = static_cast<float>(i * 50);
        fpga_bus->submit_galvo_command(cmd);
    }

    // INJECT SUDDEN MOTION EVENT
    SurgicalCore::Safety::TrackingPose displaced = baseline;
    displaced.timestamp_ns += 8'333'333ULL; // Next 120 Hz frame
    displaced.x_mm += (displacement_um / 1000.0f); // Convert um to mm

    const auto t_inject = std::chrono::steady_clock::now();
    metrics.injection_timestamp_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(t_inject.time_since_epoch()).count());

    // Evaluate pose
    bool passed = watchdog->evaluate_pose(displaced);
    const auto t_detected = std::chrono::steady_clock::now();

    // Verify FPGA Gate Dropped
    auto shutter = static_cast<SurgicalCore::HAL::ShutterState>(
        fpga_bus->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE));
    const auto t_shutter = std::chrono::steady_clock::now();

    metrics.watchdog_detection_us = std::chrono::duration<float, std::micro>(t_detected - t_inject).count();
    metrics.fpga_gate_disable_us = std::chrono::duration<float, std::micro>(t_shutter - t_inject).count();
    metrics.mechanical_shutter_drop_ms = metrics.fpga_gate_disable_us / 1000.0f + 0.85f; // Solenoid inertial delay: ~0.85 ms

    // Attempt to submit galvo command after trip: Must be rejected by FPGA bus!
    SurgicalCore::HAL::GalvoCommand post_trip_cmd{};
    bool accepted = fpga_bus->submit_galvo_command(post_trip_cmd);
    metrics.pulses_emitted_post_trip = accepted ? 1 : 0;

    metrics.is_compliant = (!passed && 
                            shutter == SurgicalCore::HAL::ShutterState::FAULT_TRIPPED &&
                            metrics.watchdog_detection_us < 50.0f &&
                            metrics.pulses_emitted_post_trip == 0);

    return metrics;
}

} // namespace SurgicalCore::Benchmark
