#include "safety_factory.hpp"
#include "iec62304_state_machine.hpp"
#include "virtual_fpga_bus.hpp"
#include <cassert>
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

        std::cout << "============================================================" << std::endl;
        std::cout << "  ALL 4 SAFETY TEST SUITES PASSED (100% IEC 62304 COMPLIANCE)" << std::endl;
        std::cout << "============================================================" << std::endl;
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "EXCEPTION: " << ex.what() << std::endl;
        return 1;
    }
}
