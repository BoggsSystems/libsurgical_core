#include "surgical_core/robotics/adapters/kuka_fri_udp_driver.hpp"
#include "surgical_core/robotics/adapters/franka_fci_udp_driver.hpp"
#include "surgical_core/hal/sensor_driver.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

using namespace SurgicalCore::Robotics;
using namespace SurgicalCore::HAL;

namespace {

bool wait_until(auto&& pred, int max_ms = 500) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(max_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return pred();
}

void send_raw_udp(uint16_t dst_port, const uint8_t* data, size_t len) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    assert(fd >= 0);
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(dst_port);
    assert(::inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr) == 1);
    const ssize_t sent = ::sendto(
        fd, data, len, 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
    assert(sent == static_cast<ssize_t>(len));
    ::close(fd);
}

void test_wire_codecs_and_crc_fuzzing() {
    std::cout << "[Test 1] KUKA FRI & Franka FCI Wire Codecs + Bad CRC / Truncated Fuzzing..." << std::endl;

    // 1a. KUKA FRI valid roundtrip & corruption rejection
    KukaFriStatePacket kuka_st{};
    kuka_st.session_state = static_cast<uint8_t>(KukaFriSessionState::COMMANDING_ACTIVE);
    kuka_st.seq_id = 42ULL;
    kuka_st.q_rad[0] = 0.25f;
    kuka_st.tau_ext_nm[3] = 1.75f;
    std::array<uint8_t, sizeof(KukaFriStatePacket)> kuka_buf{};
    size_t kuka_len = 0U;
    assert(KukaFriWireCodec::encode_state(kuka_st, kuka_buf.data(), kuka_buf.size(), kuka_len));
    assert(kuka_len == sizeof(KukaFriStatePacket));

    KukaFriStatePacket kuka_dec{};
    assert(KukaFriWireCodec::decode_state(kuka_buf.data(), kuka_len, kuka_dec));
    assert(kuka_dec.seq_id == 42ULL);
    assert(std::abs(kuka_dec.q_rad[0] - 0.25f) < 1e-6f);
    assert(std::abs(kuka_dec.tau_ext_nm[3] - 1.75f) < 1e-6f);

    // Flip 1 bit in payload -> CRC mismatch
    kuka_buf[20] ^= 0x01U;
    assert(!KukaFriWireCodec::decode_state(kuka_buf.data(), kuka_len, kuka_dec));
    kuka_buf[20] ^= 0x01U;
    // Truncated packet -> reject
    assert(!KukaFriWireCodec::decode_state(kuka_buf.data(), kuka_len - 1U, kuka_dec));
    // Bad magic -> reject
    kuka_buf[0] = 'X';
    assert(!KukaFriWireCodec::decode_state(kuka_buf.data(), kuka_len, kuka_dec));

    // 1b. Franka FCI valid roundtrip & corruption rejection
    FrankaFciStatePacket franka_st{};
    franka_st.robot_mode = static_cast<uint8_t>(FrankaRobotMode::Move);
    franka_st.seq_id = 99ULL;
    franka_st.q[6] = -0.45;
    franka_st.O_F_ext_hat_K[2] = 6.5;
    std::array<uint8_t, sizeof(FrankaFciStatePacket)> franka_buf{};
    size_t franka_len = 0U;
    assert(FrankaFciWireCodec::encode_state(franka_st, franka_buf.data(), franka_buf.size(), franka_len));
    assert(franka_len == sizeof(FrankaFciStatePacket));

    FrankaFciStatePacket franka_dec{};
    assert(FrankaFciWireCodec::decode_state(franka_buf.data(), franka_len, franka_dec));
    assert(franka_dec.seq_id == 99ULL);
    assert(std::abs(franka_dec.q[6] + 0.45) < 1e-9);

    franka_buf[franka_len - 1U] ^= 0x80U; // corrupt CRC
    assert(!FrankaFciWireCodec::decode_state(franka_buf.data(), franka_len, franka_dec));
    assert(!FrankaFciWireCodec::decode_state(franka_buf.data(), 12U, franka_dec));

    // 1c. Live UDP socket fuzzing against both drivers (bad CRC + truncated + oversized)
    auto kuka_drv = create_kuka_fri_from_json(
        R"({"local_bind_ipv4":"127.0.0.1","remote_ipv4":"127.0.0.1","remote_port":0,"pacing_ms":2,"connect_wait_ms":0})");
    auto franka_drv = create_franka_fci_from_json(
        R"({"local_bind_ipv4":"127.0.0.1","remote_ipv4":"127.0.0.1","remote_port":0,"nominal_rate_hz":1000,"connect_wait_ms":0})");
    assert(kuka_drv->connect());
    assert(franka_drv->connect());
    assert(kuka_drv->bound_port() != 0U);
    assert(franka_drv->bound_port() != 0U);

    // Send malformed packets over real loopback UDP
    assert(KukaFriWireCodec::encode_state(kuka_st, kuka_buf.data(), kuka_buf.size(), kuka_len));
    kuka_buf[30] ^= 0xFFU; // corrupt CRC
    send_raw_udp(kuka_drv->bound_port(), kuka_buf.data(), kuka_len);
    send_raw_udp(kuka_drv->bound_port(), kuka_buf.data(), 17U); // truncated

    assert(FrankaFciWireCodec::encode_state(franka_st, franka_buf.data(), franka_buf.size(), franka_len));
    franka_buf[40] ^= 0xFFU; // corrupt CRC
    send_raw_udp(franka_drv->bound_port(), franka_buf.data(), franka_len);
    send_raw_udp(franka_drv->bound_port(), franka_buf.data(), 31U); // truncated

    RobotArmState tmp{};
    assert(wait_until([&]() {
        (void)kuka_drv->poll_state(tmp);
        (void)franka_drv->poll_state(tmp);
        return kuka_drv->bad_packets_received() >= 2U && franka_drv->bad_packets_received() >= 2U;
    }));
    assert(kuka_drv->packets_received() == 0U);
    assert(franka_drv->packets_received() == 0U);

    kuka_drv->disconnect();
    franka_drv->disconnect();
    std::cout << "  -> PASSED" << std::endl;
}

void test_kuka_fri_session_and_tracking() {
    std::cout << "[Test 2] KUKA LBR Med FRI Session State Machine & 7-DoF Joint/Cartesian Tracking..." << std::endl;

    SimulatedKukaFriPeer::Config peer_cfg{};
    peer_cfg.pacing_ms = 2;
    SimulatedKukaFriPeer peer(peer_cfg);
    assert(peer.start());
    assert(peer.bound_port() != 0U);
    assert(peer.session_state() == KukaFriSessionState::IDLE);

    const std::string json =
        std::string(R"({"local_bind_ipv4":"127.0.0.1","remote_ipv4":"127.0.0.1","remote_port":)") +
        std::to_string(peer.bound_port()) +
        R"(,"pacing_ms":2,"connect_wait_ms":30,"handshake_timeout_ms":300})";
    auto drv = create_kuka_fri_from_json(json);
    assert(drv->driver_name() == "Kuka_LBR_Med_FRI_UDP_7DoF");
    assert(drv->dof() == 7U);
    assert(drv->nominal_rate_hz() == 500U);
    assert(drv->session_state() == KukaFriSessionState::IDLE);

    assert(drv->connect());
    RobotArmState st{};
    assert(wait_until([&]() {
        (void)drv->poll_state(st);
        return drv->session_state() == KukaFriSessionState::MONITORING_READY;
    }));
    assert(st.is_ready);
    assert(!st.is_faulted);

    assert(drv->enable_servo());
    assert(drv->session_state() == KukaFriSessionState::COMMANDING_ACTIVE);

    // Joint-space 7-DoF tracking + external torque telemetry
    peer.inject_external_torque({0.2f, -0.4f, 0.1f, 0.5f, -0.3f, 0.2f, 0.1f});
    const std::array<float, 7> q_goal{0.35f, -0.42f, 0.28f, -0.65f, 0.22f, 0.50f, -0.30f};
    RobotArmCommand cmd{};
    cmd.dof = 7;
    cmd.mode = RobotControlMode::JointPosition;
    cmd.safety_gate = true;
    cmd.q_target_rad = q_goal;

    assert(wait_until([&]() {
        cmd.seq_id++;
        assert(drv->send_command(cmd));
        (void)drv->poll_state(st);
        float max_err = 0.0f;
        for (size_t i = 0; i < 7; ++i) {
            max_err = std::max(max_err, std::abs(st.q_rad[i] - q_goal[i]));
        }
        return max_err < 0.02f;
    }, 800));

    // Verify FK matches SerialRobotModel::make_7dof_surgical_arm()
    const auto model = SerialRobotModel::make_7dof_surgical_arm();
    const std::vector<float> q_vec(st.q_rad.begin(), st.q_rad.end());
    const auto fk_ref = model.forward_kinematics(q_vec, nullptr);
    for (size_t i = 0; i < 16; ++i) {
        assert(std::abs(st.T_base_ee[i] - fk_ref.m[i]) < 1e-3f);
    }
    assert(std::abs(drv->last_tau_ext_nm()[3] - 0.5f) < 1e-5f);

    // Cartesian pose tracking: offset target EE pose by +25 mm in X and -20 mm in Z from current FK
    auto T_target = fk_ref.m;
    T_target[3] += 25.0f;
    T_target[11] -= 20.0f;

    RobotArmCommand cart_cmd{};
    cart_cmd.dof = 7;
    cart_cmd.mode = RobotControlMode::CartesianPose;
    cart_cmd.safety_gate = true;
    cart_cmd.T_target_base_ee = T_target;

    assert(wait_until([&]() {
        cart_cmd.seq_id++;
        assert(drv->send_command(cart_cmd));
        (void)drv->poll_state(st);
        const float dx = st.T_base_ee[3] - T_target[3];
        const float dy = st.T_base_ee[7] - T_target[7];
        const float dz = st.T_base_ee[11] - T_target[11];
        return std::sqrt(dx * dx + dy * dy + dz * dz) < 2.0f;
    }, 1000));

    // Safety gate false -> immediate hold-position clamp
    RobotArmCommand distant_cmd{};
    distant_cmd.dof = 7;
    distant_cmd.mode = RobotControlMode::JointPosition;
    distant_cmd.safety_gate = false;
    distant_cmd.q_target_rad = {-1.2f, 1.0f, -1.2f, 1.0f, -1.2f, 1.0f, -1.2f};
    assert(drv->send_command(distant_cmd));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    (void)drv->poll_state(st);
    const auto frozen_q = st.q_rad;
    for (int k = 0; k < 10; ++k) {
        assert(drv->send_command(distant_cmd));
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        (void)drv->poll_state(st);
        for (size_t i = 0; i < 7; ++i) {
            assert(std::abs(st.q_rad[i] - frozen_q[i]) < 1e-4f);
            assert(std::abs(st.dq_rad_s[i]) < 1e-3f);
        }
    }
    assert(!peer.last_rx_safety_gate());

    // Quick stop drops out of COMMANDING_ACTIVE
    assert(drv->enable_servo());
    assert(drv->session_state() == KukaFriSessionState::COMMANDING_ACTIVE);
    assert(drv->quick_stop());
    assert(drv->session_state() != KukaFriSessionState::COMMANDING_ACTIVE);

    drv->disconnect();
    peer.stop();
    std::cout << "  -> PASSED" << std::endl;
}

void test_franka_fci_tracking_safety_and_reflex_veto() {
    std::cout << "[Test 3] Franka FR3 FCI 1 kHz UDP Tracking, safety_gate Freeze & Reflex Fault Veto..." << std::endl;

    // Optional dlopen shim failure when require_shim = true
    auto bad_shim = create_franka_fci_from_json(
        R"({"libfranka_shim_path":"/nonexistent/libfranka_shim.dylib","require_shim":true})");
    assert(!bad_shim->connect());
    assert(!bad_shim->last_error().empty());

    SimulatedFrankaFciPeer peer;
    assert(peer.start());
    assert(peer.bound_port() != 0U);

    const std::string json =
        std::string(R"({"local_bind_ipv4":"127.0.0.1","remote_ipv4":"127.0.0.1","remote_port":)") +
        std::to_string(peer.bound_port()) +
        R"(,"nominal_rate_hz":1000,"connect_wait_ms":30,"handshake_timeout_ms":300})";
    auto drv = create_franka_fci_from_json(json);
    assert(drv->driver_name() == "Franka_FR3_FCI_UDP_7DoF");
    assert(drv->nominal_rate_hz() == 1000U);
    assert(drv->connect());

    RobotArmState st{};
    assert(wait_until([&]() {
        return drv->poll_state(st);
    }));
    assert(drv->robot_mode() == FrankaRobotMode::Idle);
    assert(drv->enable_servo());
    assert(drv->robot_mode() == FrankaRobotMode::Move);

    peer.inject_external_wrench({3.0, -4.0, 0.0, 0.1, 0.2, -0.1});

    const std::array<float, 7> q_goal{-0.25f, 0.40f, -0.35f, 0.55f, -0.20f, 0.30f, 0.45f};
    RobotArmCommand cmd{};
    cmd.dof = 7;
    cmd.mode = RobotControlMode::JointPosition;
    cmd.safety_gate = true;
    cmd.q_target_rad = q_goal;

    assert(wait_until([&]() {
        cmd.seq_id++;
        assert(drv->send_command(cmd));
        (void)drv->poll_state(st);
        float max_err = 0.0f;
        for (size_t i = 0; i < 7; ++i) {
            max_err = std::max(max_err, std::abs(st.q_rad[i] - q_goal[i]));
        }
        return max_err < 0.02f;
    }, 800));

    assert(std::abs(st.external_wrench_6d[0] - 3.0f) < 1e-4f);
    assert(std::abs(st.external_wrench_6d[1] + 4.0f) < 1e-4f);

    // Cartesian pose tracking via FCI
    const auto model = SerialRobotModel::make_7dof_surgical_arm();
    const std::vector<float> q_vec(st.q_rad.begin(), st.q_rad.end());
    auto T_target = model.forward_kinematics(q_vec, nullptr).m;
    T_target[7] += 22.0f; // +22 mm Y
    T_target[11] += 15.0f; // +15 mm Z
    RobotArmCommand cart_cmd{};
    cart_cmd.dof = 7;
    cart_cmd.mode = RobotControlMode::CartesianPose;
    cart_cmd.safety_gate = true;
    cart_cmd.T_target_base_ee = T_target;
    assert(wait_until([&]() {
        cart_cmd.seq_id++;
        assert(drv->send_command(cart_cmd));
        (void)drv->poll_state(st);
        const float dx = st.T_base_ee[3] - T_target[3];
        const float dy = st.T_base_ee[7] - T_target[7];
        const float dz = st.T_base_ee[11] - T_target[11];
        return std::sqrt(dx * dx + dy * dy + dz * dz) < 2.0f;
    }, 1000));

    // safety_gate == false -> immediate motion freeze
    RobotArmCommand freeze_cmd{};
    freeze_cmd.dof = 7;
    freeze_cmd.mode = RobotControlMode::JointPosition;
    freeze_cmd.safety_gate = false;
    freeze_cmd.q_target_rad = {1.5f, -1.5f, 1.5f, -1.5f, 1.5f, -1.5f, 1.5f};
    assert(drv->send_command(freeze_cmd));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    (void)drv->poll_state(st);
    const auto frozen_q = st.q_rad;
    for (int k = 0; k < 10; ++k) {
        assert(drv->send_command(freeze_cmd));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        (void)drv->poll_state(st);
        for (size_t i = 0; i < 7; ++i) {
            assert(std::abs(st.q_rad[i] - frozen_q[i]) < 1e-4f);
            assert(std::abs(st.dq_rad_s[i]) < 1e-3f);
        }
    }

    // Reflex fault injection -> fault latching + servo/command veto
    peer.inject_reflex_fault(true);
    assert(wait_until([&]() {
        (void)drv->poll_state(st);
        return drv->is_faulted() && drv->is_reflex_latched() &&
               st.operating_state == RobotOperatingState::Faulted &&
               st.reflex_or_estop_active;
    }));
    assert(!drv->enable_servo());
    cmd.safety_gate = true;
    assert(!drv->send_command(cmd));

    // Clear fault on hardware twin and verify explicit Reflex recovery
    peer.inject_reflex_fault(false);
    assert(drv->is_faulted()); // remains latched until explicit recovery!
    assert(drv->recover_from_reflex());
    assert(!drv->is_faulted());
    assert(!drv->is_reflex_latched());
    assert(drv->enable_servo());

    drv->disconnect();
    peer.stop();
    std::cout << "  -> PASSED" << std::endl;
}

void test_sensor_multiplexer_and_50ms_staleness_watchdog() {
    std::cout << "[Test 4] as_sensor_driver() in SensorMultiplexerRing & >50 ms Dropout Staleness..." << std::endl;

    SimulatedKukaFriPeer kuka_peer;
    SimulatedFrankaFciPeer franka_peer;
    assert(kuka_peer.start());
    assert(franka_peer.start());

    franka_peer.inject_external_wrench({3.0, 4.0, 0.0, 0.0, 0.0, 0.0}); // ||F|| = 5.0 N

    auto kuka_drv = create_kuka_fri_from_json(
        std::string(R"({"remote_ipv4":"127.0.0.1","remote_port":)") +
        std::to_string(kuka_peer.bound_port()) + R"(,"pacing_ms":2,"connect_wait_ms":30})");
    auto franka_drv = create_franka_fci_from_json(
        std::string(R"({"remote_ipv4":"127.0.0.1","remote_port":)") +
        std::to_string(franka_peer.bound_port()) + R"(,"nominal_rate_hz":1000,"connect_wait_ms":30})");

    SensorMultiplexerRing ring;
    assert(ring.register_sensor(0U, kuka_drv->as_sensor_driver(SensorModality::OPTICAL_TRACKER_6D)));
    assert(ring.register_sensor(1U, franka_drv->as_sensor_driver(SensorModality::FORCE_BIO_TELEMETRY)));
    assert(ring.get_slot_max_staleness_ns(0U) == SensorMultiplexerRing::kDefaultMaxStalenessNs);
    assert(ring.start_all());

    const uint64_t t0_ns = 1'000'000'000ULL;
    bool both_ingested = false;
    for (int iter = 0; iter < 50; ++iter) {
        (void)ring.poll_and_fuse_tick_at(t0_ns + static_cast<uint64_t>(iter) * 1'000'000ULL);
        const auto snap = ring.get_fused_snapshot();
        if (snap.total_frames_ingested >= 2ULL && !snap.has_stale_critical_sensor &&
            snap.peak_force_newtons >= 4.9f) {
            both_ingested = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    assert(both_ingested);

    // Silence Franka FCI UDP peer (>50 ms dropout) and keep KUKA running
    franka_peer.set_dropout(true);
    // Drain any already-queued packets from slot 1 at t1
    const uint64_t t_drop_ns = t0_ns + 10'000'000ULL;
    for (int i = 0; i < 10; ++i) {
        (void)ring.poll_and_fuse_tick_at(t_drop_ns);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // Advance simulated clock by 60 ms (>50 ms TTL) with no fresh Franka packets
    (void)ring.poll_and_fuse_tick_at(t_drop_ns + 60'000'000ULL);
    const auto stale_snap = ring.get_fused_snapshot();
    assert(stale_snap.has_stale_critical_sensor);
    assert((stale_snap.stale_slot_mask & (1U << 1U)) != 0U);
    assert(stale_snap.min_tracking_confidence == 0.0f);

    ring.stop_all();
    kuka_drv->disconnect();
    franka_drv->disconnect();
    kuka_peer.stop();
    franka_peer.stop();
    std::cout << "  -> PASSED" << std::endl;
}

} // namespace

int main() {
    test_wire_codecs_and_crc_fuzzing();
    test_kuka_fri_session_and_tracking();
    test_franka_fci_tracking_safety_and_reflex_veto();
    test_sensor_multiplexer_and_50ms_staleness_watchdog();
    std::cout << "ALL LabUdpRobotArmsTestSuite TESTS PASSED!" << std::endl;
    return 0;
}
