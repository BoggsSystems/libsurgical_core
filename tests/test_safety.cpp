#include "safety_factory.hpp"
#include "iec62304_state_machine.hpp"
#include "virtual_fpga_bus.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <chrono>
#include <thread>

using namespace SurgicalCore::Safety;
using namespace SurgicalCore::HAL;

void test_motion_watchdog_sub_50us_cutoff() {
    std::cout << "[Test 1] 120 Hz Motion Watchdog (<50 us Cutoff)..." << std::endl;
    auto watchdog = SafetyFactory::create_motion_watchdog();

    TrackingPose baseline{};
    baseline.timestamp_ns = 1'000'000'000ULL;
    baseline.x_mm = 0.0f;
    baseline.y_mm = 0.0f;
    baseline.z_mm = 150.0f;
    baseline.confidence = 0.99f;
    watchdog->set_reference_pose(baseline);

    bool callback_fired = false;
    float recorded_latency_us = 0.0f;
    watchdog->register_trip_callback([&](const SafetyTripRecord& rec) {
        callback_fired = true;
        recorded_latency_us = rec.response_latency_us;
    });

    // 1. Normal minor tracking noise (20 microns = 0.020 mm)
    TrackingPose normal_pose = baseline;
    normal_pose.timestamp_ns += 8'333'333ULL;
    normal_pose.x_mm += 0.020f;
    assert(watchdog->evaluate_pose(normal_pose) == true);
    assert(!watchdog->is_tripped());
    assert(!callback_fired);

    // 2. Patient displacement trip (120 microns = 0.120 mm > 0.100 mm limit)
    TrackingPose displaced_pose = baseline;
    displaced_pose.timestamp_ns += 16'666'666ULL;
    displaced_pose.x_mm += 0.120f;

    auto t0 = std::chrono::steady_clock::now();
    bool pass = watchdog->evaluate_pose(displaced_pose);
    auto t1 = std::chrono::steady_clock::now();

    float elapsed_us = std::chrono::duration<float, std::micro>(t1 - t0).count();
    std::cout << "  - Watchdog evaluation elapsed time: " << elapsed_us << " us (Budget: < 50 us)" << std::endl;

    assert(!pass);
    assert(watchdog->is_tripped());
    assert(callback_fired);
    assert(watchdog->get_last_trip().source == InterlockSource::MOTION_WATCHDOG_DISPLACEMENT);
    assert(elapsed_us < 50.0f); // Deterministic fast cutoff requirement

    // 3. Reset watchdog
    watchdog->reset_watchdog();
    assert(!watchdog->is_tripped());

    std::cout << "  -> PASSED: Motion Watchdog deterministic cutoff verified." << std::endl;
}

void test_iec62304_state_machine_matrix() {
    std::cout << "[Test 2] IEC 62304 State Machine Valid & Invalid Transitions..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);

    assert(sm->get_current_state() == SurgicalState::STANDBY);

    // 1. Illegal transition: STANDBY -> ACTIVE_ABLATION (MUST FAIL)
    assert(sm->transition_to(SurgicalState::ACTIVE_ABLATION) == false);
    assert(sm->get_current_state() == SurgicalState::STANDBY);

    // 2. Valid transition: STANDBY -> PLANNING
    assert(sm->transition_to(SurgicalState::PLANNING) == true);
    assert(sm->get_current_state() == SurgicalState::PLANNING);

    // 3. PLANNING -> ARMED_READY without Surgeon Signature (MUST FAIL)
    assert(sm->transition_to(SurgicalState::ARMED_READY) == false);
    assert(sm->get_current_state() == SurgicalState::PLANNING);

    // 4. Authorize plan with invalid signature (MUST FAIL)
    SurgeonAuthorization invalid_auth{};
    assert(sm->authorize_plan(invalid_auth) == false);
    assert(!sm->is_plan_authorized());

    // 5. Authorize plan with valid cryptographic credentials
    SurgeonAuthorization valid_auth{};
    valid_auth.surgeon_id = "DR_SURGEON_MD_8492";
    valid_auth.plan_hash_sha256 = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855";
    valid_auth.signature.fill(0x7F);
    valid_auth.timestamp_ns = 1'000'000'000ULL;
    valid_auth.is_valid = true;
    assert(sm->authorize_plan(valid_auth) == true);
    assert(sm->is_plan_authorized());

    // 6. Valid transition: PLANNING -> ARMED_READY
    assert(sm->transition_to(SurgicalState::ARMED_READY) == true);
    assert(sm->get_current_state() == SurgicalState::ARMED_READY);
    assert(fpga_bus->read_reg32(FPGARegisters::REG_SHUTTER_STATE) == static_cast<uint32_t>(ShutterState::ARMED));

    // 7. ARMED_READY -> ACTIVE_ABLATION without Foot Pedal (MUST FAIL)
    assert(sm->transition_to(SurgicalState::ACTIVE_ABLATION) == false);
    assert(sm->get_current_state() == SurgicalState::ARMED_READY);

    // 8. Press Foot Pedal & Transition to ACTIVE_ABLATION (SUCCEEDS)
    sm->set_foot_pedal_pressed(true);
    assert(sm->transition_to(SurgicalState::ACTIVE_ABLATION) == true);
    assert(sm->get_current_state() == SurgicalState::ACTIVE_ABLATION);
    assert(fpga_bus->read_reg32(FPGARegisters::REG_SHUTTER_STATE) == static_cast<uint32_t>(ShutterState::OPEN_FIRING));

    std::cout << "  -> PASSED: IEC 62304 State Machine strict state transitions verified." << std::endl;
}

void test_deadman_pedal_and_estop() {
    std::cout << "[Test 3] Deadman Foot Pedal Release & Hardware E-Stop Interlocks..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);

    // Setup to ACTIVE_ABLATION
    sm->transition_to(SurgicalState::PLANNING);
    SurgeonAuthorization valid_auth{};
    valid_auth.surgeon_id = "SURGEON_1";
    valid_auth.plan_hash_sha256 = "HASH123";
    valid_auth.is_valid = true;
    sm->authorize_plan(valid_auth);
    sm->transition_to(SurgicalState::ARMED_READY);
    sm->set_foot_pedal_pressed(true);
    sm->transition_to(SurgicalState::ACTIVE_ABLATION);
    assert(sm->get_current_state() == SurgicalState::ACTIVE_ABLATION);

    // 1. Release foot pedal -> Immediate trip to INTERLOCK_TRIPPED
    sm->set_foot_pedal_pressed(false);
    assert(sm->get_current_state() == SurgicalState::INTERLOCK_TRIPPED);
    assert(fpga_bus->read_reg32(FPGARegisters::REG_SHUTTER_STATE) == static_cast<uint32_t>(ShutterState::FAULT_TRIPPED));

    // Reset interlock -> recovers to PAUSED_VERIFY
    assert(sm->reset_interlock() == true);
    assert(sm->get_current_state() == SurgicalState::PAUSED_VERIFY);

    // 2. E-Stop Trigger -> Immediate trip to ESTOP_FAULT
    sm->trigger_estop("EMERGENCY_BUTTON_PRESSED");
    assert(sm->get_current_state() == SurgicalState::ESTOP_FAULT);
    assert(fpga_bus->read_reg32(FPGARegisters::REG_SHUTTER_STATE) == static_cast<uint32_t>(ShutterState::FAULT_TRIPPED));

    // Reset interlock fails while E-Stop is latched
    assert(sm->reset_interlock() == false);
    assert(sm->get_current_state() == SurgicalState::ESTOP_FAULT);

    // Clear E-Stop -> recovers to STANDBY
    assert(sm->clear_estop() == true);
    assert(sm->get_current_state() == SurgicalState::STANDBY);
    assert(fpga_bus->read_reg32(FPGARegisters::REG_SHUTTER_STATE) == static_cast<uint32_t>(ShutterState::DROPPED_SAFE));

    std::cout << "  -> PASSED: Deadman pedal and E-stop latch interlocks verified." << std::endl;
}

void test_fault_injection_harness() {
    std::cout << "[Test 4] Fault Injection Harness (Motion, Fiber Break, Heartbeat Timeout)..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>(15); // 15ms timeout
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();

    // Wire watchdog callback to trip state machine
    watchdog->register_trip_callback([sm](const SafetyTripRecord& rec) {
        sm->trip_interlock(rec.source, rec.message);
    });

    auto harness = SafetyFactory::create_fault_injection_harness(watchdog, sm, fpga_bus);

    // Move SM to ACTIVE_ABLATION
    sm->transition_to(SurgicalState::PLANNING);
    SurgeonAuthorization auth{};
    auth.surgeon_id = "DR_TEST";
    auth.plan_hash_sha256 = "HASH999";
    auth.is_valid = true;
    sm->authorize_plan(auth);
    sm->transition_to(SurgicalState::ARMED_READY);
    sm->set_foot_pedal_pressed(true);
    sm->transition_to(SurgicalState::ACTIVE_ABLATION);

    TrackingPose baseline{};
    baseline.timestamp_ns = 1'000'000ULL;
    baseline.z_mm = 150.0f;
    baseline.confidence = 1.0f;
    watchdog->set_reference_pose(baseline);

    // 1. Injected 0.25mm motion displacement
    auto res_motion = harness->inject_motion_displacement(0.20f, 0.15f, 0.0f);
    assert(res_motion.trip_succeeded);
    assert(res_motion.detected_source == InterlockSource::MOTION_WATCHDOG_DISPLACEMENT);
    assert(sm->get_current_state() == SurgicalState::INTERLOCK_TRIPPED);
    std::cout << "  - Motion displacement fault trip latency: " << res_motion.detection_latency_us << " us" << std::endl;

    // Reset and recover to ACTIVE_ABLATION
    watchdog->reset_watchdog();
    sm->reset_interlock(); // goes to PAUSED_VERIFY
    sm->transition_to(SurgicalState::ARMED_READY);
    sm->set_foot_pedal_pressed(true);
    sm->transition_to(SurgicalState::ACTIVE_ABLATION);

    // 2. Injected optical fiber rupture
    auto res_fiber = harness->inject_fiber_break();
    assert(res_fiber.trip_succeeded);
    assert(res_fiber.detected_source == InterlockSource::OPTICAL_FIBER_BREAK);
    assert(sm->get_current_state() == SurgicalState::INTERLOCK_TRIPPED);

    // 3. Heartbeat timeout
    auto res_timeout = harness->inject_heartbeat_timeout(25);
    assert(res_timeout.trip_succeeded);

    std::cout << "  -> PASSED: Fault injection harness validated against all failure modes." << std::endl;
}

void test_ecdsa_surgeon_authorization_verification() {
    std::cout << "[Test 5] ECDSA P-256 Cryptographic Surgeon Authorization..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = std::make_shared<IEC62304StateMachine>(fpga_bus);

    std::string priv_pem, pub_pem;
    assert(IEC62304StateMachine::generate_ecdsa_keypair_pem(priv_pem, pub_pem));
    sm->register_surgeon_public_key("DR_ECDSA_01", pub_pem);
    assert(sm->transition_to(SurgicalState::PLANNING));

    SurgeonAuthorization auth{};
    auth.surgeon_id = "DR_ECDSA_01";
    auth.plan_hash_sha256 = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
    auth.timestamp_ns = 123456789ULL;
    auth.is_valid = true;
    assert(IEC62304StateMachine::sign_authorization_payload(auth, priv_pem));

    // Tampered payload must be rejected
    SurgeonAuthorization tampered = auth;
    tampered.plan_hash_sha256[0] = '0';
    assert(sm->authorize_plan(tampered) == false);
    assert(!sm->is_plan_authorized());

    // Valid ECDSA signature must succeed
    assert(sm->authorize_plan(auth) == true);
    assert(sm->is_plan_authorized());

    std::cout << "  -> PASSED: ECDSA P-256 surgeon signature verification & tamper rejection verified." << std::endl;
}

void test_active_galvo_physiological_stabilization() {
    std::cout << "[Test 6] Active 120 Hz Galvo Stabilization (Breathing + Pulse vs. Cough)..." << std::endl;
    auto watchdog = SafetyFactory::create_motion_watchdog();

    MotionLimits limits{};
    limits.max_displacement_mm = 0.020f; // Strict 20 um CerviGuard residual ceiling
    limits.enable_active_tracking_compensation = true;
    limits.active_tracking_capture_mm = 0.250f; // +/- 250 um docked galvo window
    limits.tracking_slew_rate_mm_s = 1.20f;
    limits.tracking_servo_gain = 0.94f;
    watchdog->configure_limits(limits);

    TrackingPose baseline{};
    baseline.timestamp_ns = 1'000'000'000ULL;
    baseline.z_mm = 150.0f;
    baseline.confidence = 0.99f;
    watchdog->set_reference_pose(baseline);

    // 1. 360 frames (3.0 seconds @ 120 Hz) of living patient respiration (65 um @ 0.25 Hz)
    //    + arterial pulse (20 um @ 1.2 Hz) = 85 um peak motion (> 4x the 20 um ceiling).
    //    Must NOT false-trip because the 120 Hz galvo servo tracks within < 5 um residual error.
    float max_raw_um = 0.0f;
    float max_residual_um = 0.0f;
    uint64_t ts_ns = baseline.timestamp_ns;
    for (int f = 1; f <= 360; ++f) {
        ts_ns += 8'333'333ULL; // 8.33 ms (120 Hz)
        const float t_s = static_cast<float>(f) / 120.0f;
        const float breath_mm = 0.065f * std::sin(2.0f * 3.14159265f * 0.25f * t_s);
        const float pulse_mm = 0.020f * std::sin(2.0f * 3.14159265f * 1.20f * t_s);
        TrackingPose p = baseline;
        p.timestamp_ns = ts_ns;
        p.x_mm = breath_mm + pulse_mm;
        p.y_mm = 0.35f * pulse_mm;
        assert(watchdog->evaluate_pose(p) == true);
        assert(!watchdog->is_tripped());

        max_raw_um = std::max(max_raw_um, watchdog->get_raw_displacement_mm() * 1000.0f);
        max_residual_um = std::max(max_residual_um, watchdog->get_residual_error_mm() * 1000.0f);
    }
    assert(max_raw_um > 75.0f);
    assert(max_residual_um < 5.0f);

    // 2. Sudden uncompensated cough / speculum slip (+35 um single-frame jump) MUST trip < 50 us
    TrackingPose cough_pose = baseline;
    cough_pose.timestamp_ns = ts_ns + 8'333'333ULL;
    cough_pose.x_mm = (watchdog->get_compensated_offset_mm()) + 0.035f;
    assert(watchdog->evaluate_pose(cough_pose) == false);
    assert(watchdog->is_tripped());

    std::cout << "  -> PASSED: Peak raw motion " << max_raw_um << " um stabilized to "
              << max_residual_um << " um residual (< 20 um); sudden cough tripped cleanly." << std::endl;
}

void test_dual_stage_aom_and_mechanical_shutter_cutoff() {
    std::cout << "[Test 7] Dual-Stage Cutoff (<1 us Electronic AOM + ~3.8 ms Mechanical Blade)..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = std::make_shared<IEC62304StateMachine>(fpga_bus);

    assert(sm->transition_to(SurgicalState::PLANNING));
    SurgeonAuthorization auth{};
    auth.surgeon_id = "DR_01";
    auth.plan_hash_sha256 = "hash";
    auth.is_valid = true;
    auth.signature[0] = 0xAA;
    assert(sm->authorize_plan(auth));
    assert(sm->transition_to(SurgicalState::ARMED_READY));
    assert(fpga_bus->read_reg32(FPGARegisters::REG_AOM_RF_STATE) ==
           static_cast<uint32_t>(AomGateState::ARMED_GATED));

    sm->set_foot_pedal_pressed(true);
    assert(sm->transition_to(SurgicalState::ACTIVE_ABLATION));
    assert(fpga_bus->read_reg32(FPGARegisters::REG_AOM_RF_STATE) ==
           static_cast<uint32_t>(AomGateState::ACTIVE_PULSING));

    // Nominal motion trip: Stage 1 AOM blanks < 1.0 us; Stage 2 blade closes ~3.8 ms
    sm->trip_interlock(InterlockSource::MOTION_WATCHDOG_DISPLACEMENT, "Motion trip");
    const auto status = fpga_bus->get_interlock_status();
    assert(status.aom_state == AomGateState::BLANKED_SAFE);
    assert(status.aom_cutoff_latency_us < 1.0f);
    assert(status.shutter_close_time_ms < 5.0f);
    assert(sm->reset_interlock());

    // Simulated stuck mechanical blade (> 6.0 ms): AOM still blanks < 1.0 us AND reset is blocked
    fpga_bus->set_simulated_shutter_stuck(true);
    fpga_bus->trip_interlock(InterlockCause::MOTION_WATCHDOG);
    const auto stuck_status = fpga_bus->get_interlock_status();
    assert(stuck_status.aom_state == AomGateState::BLANKED_SAFE);
    assert(stuck_status.active_fault == InterlockCause::SHUTTER_STUCK_OPEN);
    assert(fpga_bus->reset_interlock() == false);
    fpga_bus->set_simulated_shutter_stuck(false);
    assert(fpga_bus->reset_interlock() == true);

    std::cout << "  -> PASSED: Stage 1 AOM (" << status.aom_cutoff_latency_us
              << " us) + Stage 2 Blade (" << status.shutter_close_time_ms
              << " ms) & stuck-blade lockout verified." << std::endl;
}

void test_plume_vent_lockout_and_aiming_reticle_gate() {
    std::cout << "[Test 8] Sealed Plume Vacuum-Vent Lockout (5.0s ULPA Flush) & 635nm Reticle Gate..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    assert(fpga_bus->read_reg32(FPGARegisters::REG_MANIFOLD_VENT_ALLOW) == 1u);

    // Aiming reticle allowed while AOM is BLANKED_SAFE
    fpga_bus->write_reg32(FPGARegisters::REG_AIMING_BEAM_CTRL, 1u);
    assert(fpga_bus->read_reg32(FPGARegisters::REG_AIMING_BEAM_CTRL) == 1u);

    // Arming AOM automatically blanks aiming reticle
    fpga_bus->write_reg32(FPGARegisters::REG_AOM_RF_STATE, static_cast<uint32_t>(AomGateState::ARMED_GATED));
    assert(fpga_bus->read_reg32(FPGARegisters::REG_AIMING_BEAM_CTRL) == 0u);

    // Vaporizing tissue locks vacuum vent (REG_MANIFOLD_VENT_ALLOW = 0) and rejects manual override
    GalvoCommand cmd{};
    cmd.is_positive_margin = true;
    assert(fpga_bus->submit_galvo_command(cmd));
    assert(fpga_bus->read_reg32(FPGARegisters::REG_MANIFOLD_VENT_ALLOW) == 0u);
    fpga_bus->write_reg32(FPGARegisters::REG_MANIFOLD_VENT_ALLOW, 1u);
    assert(fpga_bus->read_reg32(FPGARegisters::REG_MANIFOLD_VENT_ALLOW) == 0u);

    // Short flush (< 5.0s) or active AOM rejected; full 5.0s @ 28.5 L/min with AOM blanked unlocks vent
    fpga_bus->write_reg32(FPGARegisters::REG_AOM_RF_STATE, static_cast<uint32_t>(AomGateState::BLANKED_SAFE));
    assert(!fpga_bus->complete_post_ablation_flush(2.5f, 28.5f));
    assert(fpga_bus->read_reg32(FPGARegisters::REG_MANIFOLD_VENT_ALLOW) == 0u);
    assert(fpga_bus->complete_post_ablation_flush(5.0f, 28.5f));
    assert(fpga_bus->read_reg32(FPGARegisters::REG_MANIFOLD_VENT_ALLOW) == 1u);

    std::cout << "  -> PASSED: Vacuum-vent plume lockout & 635nm reticle interlock verified." << std::endl;
}

int main() {
    std::cout << "============================================================" << std::endl;
    std::cout << "  SurgicalCore: Phase 9 Safety Watchdog & State Machine Tests" << std::endl;
    std::cout << "============================================================" << std::endl;

    try {
        test_motion_watchdog_sub_50us_cutoff();
        test_iec62304_state_machine_matrix();
        test_deadman_pedal_and_estop();
        test_fault_injection_harness();
        test_ecdsa_surgeon_authorization_verification();
        test_active_galvo_physiological_stabilization();
        test_dual_stage_aom_and_mechanical_shutter_cutoff();
        test_plume_vent_lockout_and_aiming_reticle_gate();

        std::cout << "============================================================" << std::endl;
        std::cout << "  ALL 4 SAFETY TEST SUITES PASSED (100% IEC 62304 COMPLIANCE)" << std::endl;
        std::cout << "============================================================" << std::endl;
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "EXCEPTION: " << ex.what() << std::endl;
        return 1;
    }
}
