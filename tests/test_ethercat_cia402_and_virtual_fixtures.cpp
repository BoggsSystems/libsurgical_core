#include "surgical_core/robotics/ethercat_master_actuator_driver.hpp"
#include "surgical_core/robotics/robot_virtual_fixture_controller.hpp"
#include "surgical_core/robotics/virtual_cia402_slave_twin.hpp"
#include "hal/virtual/virtual_fpga_bus.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

using namespace SurgicalCore::Robotics;
using namespace SurgicalCore::HAL;
using SurgicalCore::Registration::Point3D;

namespace {

void test_ethercat_raw_0x88a4_codec() {
    std::cout << "[Test 1] Raw Layer-2 EtherCAT (0x88A4) Frame Codec..." << std::endl;

    EtherCatFrame frame;
    EtherCatDatagram dg1;
    dg1.cmd = EtherCatCommand::LRW;
    dg1.idx = 0x2A;
    dg1.addr = 0x00010000U;
    dg1.data.assign(TOTAL_PDO_BYTES, 0x5AU);
    dg1.wkc = 0U;

    EtherCatDatagram dg2;
    dg2.cmd = EtherCatCommand::FPRD;
    dg2.idx = 0x2B;
    dg2.addr = EtherCatDatagram::pack_phys_addr(0x1001U, ETHERCAT_DC_REG_SYS_TIME);
    dg2.data.assign(8, 0x11U);
    dg2.wkc = 1U;

    frame.datagrams = {dg1, dg2};
    auto raw = EtherCatFrameCodec::encode(frame);
    assert(raw.size() >= 60);
    // Big-endian EtherType 0x88A4 at bytes 12..13
    assert(raw[12] == 0x88U && raw[13] == 0xA4U);

    EtherCatFrame decoded;
    assert(EtherCatFrameCodec::decode(raw, decoded));
    assert(decoded.datagrams.size() == 2);
    assert(decoded.datagrams[0].cmd == EtherCatCommand::LRW);
    assert(decoded.datagrams[0].idx == 0x2A);
    assert(decoded.datagrams[0].data.size() == TOTAL_PDO_BYTES);
    assert(decoded.datagrams[1].cmd == EtherCatCommand::FPRD);
    assert(decoded.datagrams[1].wkc == 1U);

    // Reject non-0x88A4 ethertype
    raw[12] = 0x08U;
    raw[13] = 0x00U;
    assert(!EtherCatFrameCodec::decode(raw, decoded));

    std::cout << "  -> PASSED: Raw Layer-2 0x88A4 codec verified." << std::endl;
}

void test_cia402_csp_cst_and_dc_sync0() {
    std::cout << "[Test 2] EtherCAT Master + 6-Axis CiA 402 Twin (CSP/CST + DC SYNC0)..." << std::endl;

    auto twin = std::make_shared<VirtualCia402SixAxisSlaveTwin>(150.0 /* +150 ppm DC drift */, 5000);
    auto transport = std::make_shared<LoopbackEtherCatTransport>(
        [twin](const std::vector<uint8_t>& tx, std::vector<uint8_t>& rx) {
            return twin->process_frame(tx, rx);
        });
    auto dc_sync = std::make_shared<PiDistributedClockSync>(0.25, 0.05);
    EtherCatMasterActuatorDriver driver(transport, dc_sync, 0x1001U, 2000U);

    // IActuatorDriver contract
    assert(driver.phy_id() == ActuatorPhyId::ROBOT_CANFD);
    assert(driver.default_pacer_hz() == 2000U);
    assert(driver.driver_name().find("0x88A4") != std::string::npos);

    assert(driver.initialize_bus("ecat0"));
    assert(driver.is_bus_initialized());
    assert(twin->configured_station_address() == 0x1001U);
    assert(twin->sync0_cycle_ns() == 500000U);

    // Transition all 6 axes: Shutdown(0x0006) -> SwitchOn(0x0007) -> EnableOp(0x000F) in CSP(0x08)
    assert(driver.enable_operation(Cia402ModeOfOperation::CyclicSynchronousPosition));
    for (size_t ax = 0; ax < NUM_ROBOT_AXES; ++ax) {
        assert(twin->axis_state(ax) == Cia402State::OperationEnabled);
    }

    // Verify HAL FPGA FIFO push parity + gate
    VirtualFPGABus fpga;
    ActuatorSetpoint sp{};
    sp.ch_a = 120;
    sp.ch_b = -80;
    sp.ch_c = 500;
    sp.actuation_gate = true;
    auto packed = driver.pack_setpoint(sp);
    assert(ActuatorFramePacker::verify_even_parity(packed.raw));
    assert(driver.push_to_fpga(fpga, sp));

    // Cyclic CSP trajectory + DC SYNC0 drift tracking (50 cycles @ 2 kHz)
    std::array<AxisFeedback, NUM_ROBOT_AXES> fb{};
    uint64_t master_ns = driver.cyclic_frames_exchanged() * 500'000ULL;
    for (int step = 1; step <= 50; ++step) {
        std::array<AxisCommand, NUM_ROBOT_AXES> cmds{};
        for (size_t ax = 0; ax < NUM_ROBOT_AXES; ++ax) {
            cmds[ax].controlword = Cia402Controlword::EnableOperation;
            cmds[ax].mode = Cia402ModeOfOperation::CyclicSynchronousPosition;
            cmds[ax].target_position_counts = step * static_cast<int32_t>(100 + ax * 25);
        }
        master_ns += 500'000ULL;
        assert(driver.cyclic_exchange(cmds, fb, master_ns));
        assert(driver.last_pdo_wkc() == 3U);
        for (size_t ax = 0; ax < NUM_ROBOT_AXES; ++ax) {
            assert(fb[ax].state == Cia402State::OperationEnabled);
            assert(fb[ax].mode_display == Cia402ModeOfOperation::CyclicSynchronousPosition);
            assert(fb[ax].actual_position_counts == step * static_cast<int32_t>(100 + ax * 25));
        }
    }

    // +150 ppm slave clock drift produces positive phase error and >500000 ns compensated cycle
    assert(driver.dc_phase_error_ns() > 0);
    assert(driver.dc_compensated_cycle_ns() > 500000);

    // Switch to CST (0x0A) torque mode
    for (int step = 1; step <= 20; ++step) {
        std::array<AxisCommand, NUM_ROBOT_AXES> cmds{};
        for (size_t ax = 0; ax < NUM_ROBOT_AXES; ++ax) {
            cmds[ax].controlword = Cia402Controlword::EnableOperation;
            cmds[ax].mode = Cia402ModeOfOperation::CyclicSynchronousTorque;
            cmds[ax].target_torque_per_thousand = 250;
        }
        master_ns += 500'000ULL;
        assert(driver.cyclic_exchange(cmds, fb, master_ns));
        assert(fb[0].mode_display == Cia402ModeOfOperation::CyclicSynchronousTorque);
        assert(fb[0].actual_torque_per_thousand == 250);
    }

    // Quick Stop (0x0002)
    assert(driver.quick_stop());
    for (size_t ax = 0; ax < NUM_ROBOT_AXES; ++ax) {
        assert(twin->axis_state(ax) == Cia402State::QuickStopActive);
    }

    std::cout << "  -> PASSED: 6-axis CiA 402 CSP/CST, WKC, and DC SYNC0 drift compensation verified." << std::endl;
}

void test_ethercat_fault_injections_and_recovery() {
    std::cout << "[Test 3] EtherCAT WKC Drop, Drive Fault, & Following-Error Fault Injection..." << std::endl;

    auto twin = std::make_shared<VirtualCia402SixAxisSlaveTwin>(0.0, 2000);
    auto transport = std::make_shared<LoopbackEtherCatTransport>(
        [twin](const std::vector<uint8_t>& tx, std::vector<uint8_t>& rx) {
            return twin->process_frame(tx, rx);
        });
    EtherCatMasterActuatorDriver driver(transport);
    assert(driver.initialize_bus("ecat0"));
    assert(driver.enable_operation(Cia402ModeOfOperation::CyclicSynchronousPosition));

    std::array<AxisCommand, NUM_ROBOT_AXES> cmds{};
    for (auto& c : cmds) {
        c.controlword = Cia402Controlword::EnableOperation;
        c.mode = Cia402ModeOfOperation::CyclicSynchronousPosition;
    }
    std::array<AxisFeedback, NUM_ROBOT_AXES> fb{};

    // 1. WKC drop must fault immediately and fail-closed on HAL push_to_fpga
    twin->inject_wkc_drop(1U, 1U);
    assert(!driver.cyclic_exchange(cmds, fb, 1'000'000ULL));
    assert(driver.is_faulted());
    VirtualFPGABus fpga;
    ActuatorSetpoint gated_sp{};
    gated_sp.actuation_gate = true;
    assert(!driver.push_to_fpga(fpga, gated_sp));
    auto packed_fault = driver.pack_setpoint(gated_sp);
    assert(!packed_fault.actuation_gate());
    assert(driver.fault_reset());

    // 2. Drive fault injection on axis 2 -> detected by master -> FaultReset (0x0080) recovers
    twin->inject_drive_fault(2, 0x31U);
    assert(!driver.cyclic_exchange(cmds, fb, 1'500'000ULL));
    assert(driver.is_faulted());
    assert(driver.fault_reason().find("axis 2") != std::string::npos);

    twin->clear_fault_injections();
    assert(driver.fault_reset());
    assert(driver.enable_operation(Cia402ModeOfOperation::CyclicSynchronousPosition));

    // 3. Following error injection exceeding 2000 counts trips CiA 402 Fault (0x86)
    twin->inject_following_error(4, 9000);
    assert(!driver.cyclic_exchange(cmds, fb, 2'000'000ULL));
    assert(driver.is_faulted());
    assert(twin->axis_state(4) == Cia402State::Fault);
    assert((fb[4].statusword & Cia402StatuswordBits::FollowingError) != 0U);
    assert(fb[4].error_flags == 0x86U);

    assert(driver.fault_reset());
    assert(driver.enable_operation(Cia402ModeOfOperation::CyclicSynchronousPosition));
    assert(!driver.is_faulted());

    std::cout << "  -> PASSED: All 3 fault injection & CiA 402 recovery paths verified." << std::endl;
}

void test_6dof_7dof_dls_ik_and_nullspace() {
    std::cout << "[Test 4] 6-DoF & 7-DoF Kinematics, Finite-Diff Jacobian, Singularity-Adaptive DLS IK, & Null-Space..." << std::endl;

    auto sdf = SdfGrid3D::make_sphere_obstacle(
        32, 32, 32, 10.0f, {-150.0f, -150.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 10.0f);

    // 1. 6-DoF Jacobian validation against finite-difference FK
    auto model6 = SerialRobotModel::make_6dof_surgical_arm();
    std::vector<float> q6{0.3f, 0.5f, -0.7f, 0.4f, 0.6f, -0.2f};
    auto J6 = model6.compute_jacobian(q6);
    const float eps = 1e-3f;
    for (size_t j = 0; j < 6; ++j) {
        auto qp = q6;
        auto qm = q6;
        qp[j] += eps;
        qm[j] -= eps;
        auto Tp = model6.forward_kinematics(qp);
        auto Tm = model6.forward_kinematics(qm);
        const float dx = (Tp.m[3] - Tm.m[3]) / (2.0f * eps);
        const float dy = (Tp.m[7] - Tm.m[7]) / (2.0f * eps);
        const float dz = (Tp.m[11] - Tm.m[11]) / (2.0f * eps);
        assert(std::abs(J6[0 * 6 + j] - dx) < 0.05f);
        assert(std::abs(J6[1 * 6 + j] - dy) < 0.05f);
        assert(std::abs(J6[2 * 6 + j] - dz) < 0.05f);
    }

    // 2. Singularity-adaptive lambda: compare well-conditioned pose vs singular pose (q = 0)
    VirtualFixtureConfig cfg;
    cfg.d_saf01_mm = 1.0f;
    cfg.d_stop_mm = 2.5f;
    cfg.d_warn_mm = 10.0f;
    cfg.lambda_min = 0.01f;
    cfg.lambda_max = 0.40f;
    cfg.manipulability_threshold = 0.003f;
    RobotVirtualFixtureController ctrl6(model6, sdf, cfg);

    float lam_healthy = 0.0f, w_healthy = 0.0f;
    auto qd6 = ctrl6.solve_dls_ik(q6, {10.0f, -5.0f, 3.0f, 0.0f, 0.1f, 0.0f}, &lam_healthy, &w_healthy);
    assert(w_healthy > 0.003f);
    assert(std::abs(lam_healthy - cfg.lambda_min) < 1e-5f);

    // Check Cartesian velocity tracking accuracy J * q_dot ~= v_des
    for (int r = 0; r < 3; ++r) {
        float vr = 0.0f;
        for (size_t c = 0; c < 6; ++c) {
            vr += J6[static_cast<size_t>(r) * 6 + c] * qd6[c];
        }
        const float target_v = (r == 0) ? 10.0f : (r == 1 ? -5.0f : 3.0f);
        assert(std::abs(vr - target_v) < 0.5f);
    }

    // Singular configuration (q2=0 elbow fully extended, q4=0 wrist collinear)
    std::vector<float> q6_sing{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float lam_sing = 0.0f, w_sing = 0.0f;
    auto qd6_sing = ctrl6.solve_dls_ik(q6_sing, {0.0f, 0.0f, 15.0f, 0.0f, 0.0f, 0.0f}, &lam_sing, &w_sing);
    assert(w_sing < 1e-4f);
    assert(lam_sing > 0.39f); // Ramped right up to lambda_max
    for (float v : qd6_sing) {
        assert(std::isfinite(v) && std::abs(v) <= cfg.max_joint_vel_rad_s);
    }

    // 3. 7-DoF redundant arm null-space posture regularization
    auto model7 = SerialRobotModel::make_7dof_surgical_arm();
    RobotVirtualFixtureController ctrl7(model7, sdf, cfg);
    std::vector<float> q7{0.3f, 0.5f, -0.4f, 0.8f, 0.2f, -0.5f, 0.1f};
    std::vector<float> q7_rest{0.0f, 0.3f, 0.0f, 0.9f, 0.0f, -0.4f, 0.0f};
    ctrl7.set_preferred_posture(q7_rest);

    auto dist_to_rest = [&](const std::vector<float>& q) {
        float s = 0.0f;
        for (size_t i = 0; i < 7; ++i) {
            float d = q[i] - q7_rest[i];
            s += d * d;
        }
        return std::sqrt(s);
    };

    const float d_before = dist_to_rest(q7);
    auto step_null = ctrl7.step_control(q7, {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 0.02f);
    const float d_after = dist_to_rest(step_null.q_next_rad);
    assert(d_after < d_before); // Null-space moved joints toward preferred posture!

    // End-effector position must remain essentially stationary (< 0.15 mm) during null-space motion
    auto T_before = model7.forward_kinematics(q7);
    auto T_after = model7.forward_kinematics(step_null.q_next_rad);
    const float ee_drift = Point3D{T_before.m[3], T_before.m[7], T_before.m[11]}
                               .distance_to({T_after.m[3], T_after.m[7], T_after.m[11]});
    assert(ee_drift < 0.15f);

    std::cout << "  -> PASSED: 6-DoF/7-DoF Jacobian, adaptive DLS (lambda=" << lam_sing
              << " at singularity), & 7-DoF null-space regularization verified." << std::endl;
}

void test_sdf_anisotropic_virtual_fixtures_and_fpga_sync() {
    std::cout << "[Test 5] 3D d_SDF Anisotropic Smoothstep Virtual Fixtures & FPGA REG_MIN_SDF_UM Sync..." << std::endl;

    auto model = SerialRobotModel::make_7dof_surgical_arm();
    std::vector<float> q{0.2f, 0.4f, 0.1f, 0.9f, -0.2f, 0.5f, 0.0f};
    auto T0 = model.forward_kinematics(q);
    const Point3D p_ee{T0.m[3], T0.m[7], T0.m[11]};

    // Place a critical-structure sphere of radius 10 mm at p_ee + (15, 0, 0) mm -> d_SDF(p_ee) = 5.0 mm
    const Point3D obs_center{p_ee.x + 15.0f, p_ee.y, p_ee.z};
    auto sdf = SdfGrid3D::make_sphere_obstacle(
        41, 41, 41, 2.0f,
        {p_ee.x - 30.0f, p_ee.y - 40.0f, p_ee.z - 40.0f},
        obs_center,
        10.0f);

    VirtualFixtureConfig cfg;
    cfg.d_saf01_mm = 1.0f;  // 1000 um FPGA floor
    cfg.d_stop_mm = 0.5f;   // Intentionally <= d_saf01_mm to verify strict safety floor clamping!
    cfg.d_warn_mm = 8.0f;
    RobotVirtualFixtureController ctrl(model, sdf, cfg);
    assert(ctrl.config().d_stop_mm > ctrl.config().d_saf01_mm);

    // Override with clean calibrated thresholds: d_saf01=1.0, d_stop=2.5, d_warn=8.0
    cfg.d_stop_mm = 2.5f;
    cfg.d_warn_mm = 8.0f;
    RobotVirtualFixtureController vf(model, sdf, cfg);

    // 1. At d = 5.0 mm (midpoint in [2.5, 8.0]): inward (+X toward obstacle) attenuated, tangential (+Y) preserved
    SdfQueryResult qres;
    float alpha_mid = 0.0f;
    auto c_mid = vf.constrain_twist(p_ee, {20.0f, 15.0f, 0.0f, 0.0f, 0.0f, 0.0f}, &qres, &alpha_mid);
    assert(std::abs(qres.distance_mm - 5.0f) < 0.25f);
    assert(qres.normal.x < -0.98f); // Outward normal points from obstacle back toward p_ee (-X)
    assert(alpha_mid > 0.1f && alpha_mid < 0.9f);
    assert(c_mid[0] > 0.0f && c_mid[0] < 20.0f); // Inward +X attenuated
    assert(std::abs(c_mid[1] - 15.0f) < 0.3f);   // Tangential +Y preserved!

    // 2. At d <= d_stop (e.g. p_stop = obs_center - (12.0, 0, 0) => d = 2.0 mm <= 2.5 mm):
    //    Inward normal velocity MUST be zero while tangential sliding stays 100% intact!
    const Point3D p_at_stop{obs_center.x - 12.0f, obs_center.y, obs_center.z};
    float alpha_stop = 1.0f;
    auto c_stop = vf.constrain_twist(p_at_stop, {20.0f, 15.0f, -10.0f, 0.0f, 0.0f, 0.0f}, &qres, &alpha_stop);
    assert(alpha_stop == 0.0f);
    const float vn_out = c_stop[0] * qres.normal.x + c_stop[1] * qres.normal.y + c_stop[2] * qres.normal.z;
    assert(std::abs(vn_out) < 1e-4f);           // Zero inward motion!
    assert(std::abs(c_stop[1] - 15.0f) < 0.3f);  // Tangential Y preserved!
    assert(std::abs(c_stop[2] + 10.0f) < 0.3f);  // Tangential Z preserved!

    // Outward retreat (-X) at d_stop must NOT be blocked
    float alpha_out = 0.0f;
    auto c_retreat = vf.constrain_twist(p_at_stop, {-20.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, nullptr, &alpha_out);
    assert(alpha_out == 1.0f);
    assert(std::abs(c_retreat[0] + 20.0f) < 1e-4f);

    // 3. Closed-loop control with FPGA REG_MIN_SDF_UM sync: driving directly inward halts before SAF-01!
    VirtualFPGABus fpga;
    fpga.write_reg32(FPGARegisters::REG_SAFETY_FLOOR_UM, 1000U); // 1.0 mm SAF-01 floor
    std::vector<float> q_loop = q;
    ControlStepResult last_res;
    for (int step = 0; step < 80; ++step) {
        last_res = vf.step_control(q_loop, {30.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 0.005f, &fpga);
        q_loop = last_res.q_next_rad;
        assert(last_res.d_sdf_mm > cfg.d_saf01_mm + 0.5f); // Strictly above FPGA SAF-01 floor!
    }
    const int32_t fpga_sdf_um = static_cast<int32_t>(fpga.read_reg32(FPGARegisters::REG_MIN_SDF_UM));
    assert(fpga_sdf_um == last_res.min_sdf_um);
    assert(fpga_sdf_um > 2000);
    assert(fpga.get_interlock_status().is_cleared || fpga.read_reg32(FPGARegisters::REG_INTERLOCK_CAUSE) == 0U);

    std::cout << "  -> PASSED: Anisotropic d_SDF virtual fixture halted cleanly at d_SDF="
              << last_res.d_sdf_mm << " mm (> d_SAF01=" << cfg.d_saf01_mm
              << " mm), FPGA REG_MIN_SDF_UM=" << fpga_sdf_um << " um." << std::endl;
}

} // namespace

int main() {
    std::cout << "=====================================================================" << std::endl;
    std::cout << "  SurgicalCore: EtherCAT CiA 402 & 3D SDF Virtual Fixture Test Suite " << std::endl;
    std::cout << "=====================================================================" << std::endl;

    test_ethercat_raw_0x88a4_codec();
    test_cia402_csp_cst_and_dc_sync0();
    test_ethercat_fault_injections_and_recovery();
    test_6dof_7dof_dls_ik_and_nullspace();
    test_sdf_anisotropic_virtual_fixtures_and_fpga_sync();

    std::cout << "=====================================================================" << std::endl;
    std::cout << "  ALL 5 ETHERCAT CiA 402 & VIRTUAL FIXTURE TESTS PASSED              " << std::endl;
    std::cout << "=====================================================================" << std::endl;
    return 0;
}
