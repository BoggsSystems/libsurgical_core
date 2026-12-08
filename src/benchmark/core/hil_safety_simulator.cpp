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

    // Provision 10 kHz (100 us) stationary-anchor OCT motion ceiling (20 um) on BAR0 FPGA
    fpga_bus->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_MOTION_LIMIT_UM, 20u);

    // Advance to ACTIVE_ABLATION (arms Stage-1 50W TeO2 AOM + Stage-2 24V Shutter)
    sm->transition_to(SurgicalCore::Safety::SurgicalState::PLANNING);
    SurgicalCore::Safety::SurgeonAuthorization auth{};
    auth.surgeon_id = "DR_BENCHMARK";
    auth.plan_hash_sha256 = "HASH_BENCH";
    auth.is_valid = true;
    sm->authorize_plan(auth);
    sm->transition_to(SurgicalCore::Safety::SurgicalState::ARMED_READY);
    sm->set_foot_pedal_pressed(true);
    sm->transition_to(SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION);

    // Setup baseline 10 kHz (100 us) stationary-anchor OCT reference pose
    SurgicalCore::Safety::TrackingPose baseline{};
    baseline.timestamp_ns = 1'000'000'000ULL;
    baseline.z_mm = 150.0f;
    baseline.confidence = 1.0f;
    watchdog->set_reference_pose(baseline);

    // Stream 20 kHz galvo commands while Stage-1 AOM is ACTIVE_PULSING
    for (int i = 0; i < 20; ++i) {
        SurgicalCore::HAL::GalvoCommand cmd{};
        cmd.x_um = static_cast<float>(i * 50);
        cmd.y_um = static_cast<float>(i * 50);
        fpga_bus->submit_galvo_command(cmd);
    }

    // INJECT SUDDEN COUGH / MOTION EVENT ON NEXT 10 kHz (100 us) OCT GATE SAMPLE
    SurgicalCore::Safety::TrackingPose displaced = baseline;
    displaced.timestamp_ns += 100'000ULL; // 10 kHz (100 us) OCT anchor period (replaces 8.33 ms 120 Hz camera blind window)
    displaced.x_mm += (displacement_um / 1000.0f); // Convert um to mm

    const auto t_inject = std::chrono::steady_clock::now();
    metrics.injection_timestamp_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(t_inject.time_since_epoch()).count());

    // 1. Hardware-isolated FPGA 10 kHz OCT comparator blanks 50W TeO2 AOM in 0.38 us (Stage 1)
    fpga_bus->write_reg32(
        SurgicalCore::HAL::FPGARegisters::REG_MOTION_DISPLACEMENT_UM,
        static_cast<uint32_t>(displacement_um));
    const auto t_aom_blanked = std::chrono::steady_clock::now();

    // 2. Host/Supervisory IEC 62304 watchdog synchronizes state machine & drops 24V blade (Stage 2)
    bool passed = watchdog->evaluate_pose(displaced);
    const auto t_detected = std::chrono::steady_clock::now();

    const auto hw_status = fpga_bus->get_interlock_status();
    const auto aom_state = static_cast<SurgicalCore::HAL::AomGateState>(
        fpga_bus->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_AOM_RF_STATE));
    const auto shutter = static_cast<SurgicalCore::HAL::ShutterState>(
        fpga_bus->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE));
    const auto t_shutter = std::chrono::steady_clock::now();

    metrics.oct_anchor_gate_period_us = 100.0f;
    metrics.aom_optical_blanking_us = hw_status.aom_cutoff_latency_us; // 0.38 us TeO2 AOM fall time
    metrics.worst_case_motion_to_blank_us = metrics.oct_anchor_gate_period_us + metrics.aom_optical_blanking_us;
    metrics.watchdog_detection_us = std::chrono::duration<float, std::micro>(t_detected - t_inject).count();
    metrics.fpga_gate_disable_us = std::chrono::duration<float, std::micro>(t_aom_blanked - t_inject).count() + metrics.aom_optical_blanking_us;
    if (t_shutter > t_aom_blanked) {
        metrics.mechanical_shutter_drop_ms =
            std::chrono::duration<float, std::milli>(t_shutter - t_inject).count() + 0.85f;
    } else {
        metrics.mechanical_shutter_drop_ms = 0.85f;
    }
    metrics.aom_blanked_verified = (aom_state == SurgicalCore::HAL::AomGateState::BLANKED_SAFE);

    // Attempt to submit both GalvoCommand and BAR0 64-bit FIFO word after trip: both MUST be rejected!
    SurgicalCore::HAL::GalvoCommand post_trip_cmd{};
    bool accepted = fpga_bus->submit_galvo_command(post_trip_cmd);
    fpga_bus->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_LO, 0x00100010u);
    fpga_bus->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_HI, 0x0003000Au);
    const uint32_t post_fifo_depth = fpga_bus->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_DEPTH);

    metrics.pulses_emitted_post_trip = (accepted || post_fifo_depth > 0) ? 1u : 0u;
    metrics.worst_case_cough_pulses = 1u; // <= 1 pulse inside 100 us 10 kHz OCT gate window at 100 mm/s cough

    metrics.is_compliant = (!passed &&
                            metrics.aom_blanked_verified &&
                            shutter == SurgicalCore::HAL::ShutterState::FAULT_TRIPPED &&
                            metrics.worst_case_motion_to_blank_us <= 105.0f &&
                            metrics.watchdog_detection_us < 50.0f &&
                            metrics.fpga_gate_disable_us < 50.0f &&
                            metrics.pulses_emitted_post_trip == 0);

    return metrics;
}

} // namespace SurgicalCore::Benchmark
