#include "surgical_core/robotics/adapters/dvrk_crtk_driver.hpp"
#include "sensor_multiplexer_ring.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace SurgicalCore::Robotics;
using namespace SurgicalCore::HAL;

namespace {

int open_nonblocking_udp_rx(uint16_t& out_port) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    assert(fd >= 0);
    const int flags = ::fcntl(fd, F_GETFL, 0);
    assert(flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(0);
    assert(::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr) == 1);
    assert(::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0);

    sockaddr_in actual{};
    socklen_t len = sizeof(actual);
    assert(::getsockname(fd, reinterpret_cast<sockaddr*>(&actual), &len) == 0);
    out_port = ntohs(actual.sin_port);
    return fd;
}

template <typename Pred>
bool wait_until(Pred&& pred, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return pred();
}

void test_crtk_state_machine_disabled_enabled_homed() {
    std::cout << "[Test 1] CRTK State Machine (DISABLED -> ENABLED -> HOMED)..." << std::endl;

    SimulatedDvrkPeerConfig peer_cfg{};
    peer_cfg.arm_namespace = "/PSM1";
    peer_cfg.dof = 7;
    peer_cfg.publish_rate_hz = 500;
    SimulatedDvrkCrtkPeer peer(peer_cfg);
    assert(peer.start());
    assert(peer.bound_port() != 0U);

    const std::string arm_json =
        "{\"arm_namespace\":\"/PSM1\",\"dof\":7,\"nominal_rate_hz\":500,"
        "\"bind_ipv4\":\"127.0.0.1\",\"bind_port\":0,"
        "\"peer_ipv4\":\"127.0.0.1\",\"peer_port\":" +
        std::to_string(peer.bound_port()) + "}";
    auto arm = create_dvrk_crtk_arm_from_json(arm_json);
    assert(arm != nullptr);
    assert(arm->connect());
    assert(arm->is_connected());
    assert(arm->dof() == 7U);
    assert(arm->nominal_rate_hz() == 500U);

    auto udp = std::dynamic_pointer_cast<UdpJsonCrtkTransport>(arm->transport());
    assert(udp != nullptr && udp->bound_port() != 0U);
    peer.set_peer_port(udp->bound_port());

    RobotArmState st{};
    // 1. Initial state: DISABLED, not homed
    assert(wait_until([&]() {
        return arm->poll_state(st) &&
               arm->crtk_operating_state().state == CrtkOperatingState::DISABLED;
    }, std::chrono::milliseconds(300)));
    assert(!arm->is_homed());
    assert(st.operating_state == RobotOperatingState::Disabled);
    assert(!st.is_ready);

    // Motion commands while DISABLED must be vetoed
    RobotArmCommand premotion{};
    premotion.safety_gate = true;
    premotion.mode = RobotControlMode::JointPosition;
    premotion.q_target_rad = {0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.0f};
    assert(!arm->send_command(premotion));

    // 2. DISABLED -> ENABLED (not yet homed => Monitoring)
    assert(arm->send_state_command(CrtkStateCommand::Enable));
    assert(wait_until([&]() {
        return arm->poll_state(st) &&
               arm->crtk_operating_state().state == CrtkOperatingState::ENABLED;
    }, std::chrono::milliseconds(300)));
    assert(!arm->is_homed());
    assert(st.operating_state == RobotOperatingState::Monitoring);

    // 3. ENABLED -> HOMED
    assert(arm->send_state_command(CrtkStateCommand::Home));
    assert(wait_until([&]() {
        return arm->poll_state(st) &&
               arm->crtk_operating_state().state == CrtkOperatingState::ENABLED &&
               arm->is_homed();
    }, std::chrono::milliseconds(300)));
    assert(st.operating_state == RobotOperatingState::Homed);
    assert(st.is_ready);

    // 4. Pause / Resume / Disable transitions
    assert(arm->send_state_command(CrtkStateCommand::Pause));
    assert(wait_until([&]() {
        return arm->poll_state(st) &&
               arm->crtk_operating_state().state == CrtkOperatingState::PAUSED;
    }, std::chrono::milliseconds(300)));
    assert(!st.is_ready);

    assert(arm->send_state_command(CrtkStateCommand::Resume));
    assert(wait_until([&]() {
        return arm->poll_state(st) &&
               arm->crtk_operating_state().state == CrtkOperatingState::ENABLED &&
               arm->is_homed();
    }, std::chrono::milliseconds(300)));

    assert(arm->send_state_command(CrtkStateCommand::Disable));
    assert(wait_until([&]() {
        return arm->poll_state(st) &&
               arm->crtk_operating_state().state == CrtkOperatingState::DISABLED;
    }, std::chrono::milliseconds(300)));

    arm->disconnect();
    peer.stop();
    std::cout << "  -> PASSED: CRTK state machine DISABLED -> ENABLED -> HOMED -> PAUSED -> DISABLED verified." << std::endl;
}

void test_500hz_closed_loop_and_safety_gate_freeze() {
    std::cout << "[Test 2] 500 Hz measured_cp/servo_cp Closed Loop & safety_gate==false Freeze..." << std::endl;

    SimulatedDvrkPeerConfig peer_cfg{};
    peer_cfg.arm_namespace = "/MTMR";
    peer_cfg.dof = 7;
    peer_cfg.publish_rate_hz = 500;
    SimulatedDvrkCrtkPeer peer(peer_cfg);
    assert(peer.start());

    DvrkCrtkArmConfig arm_cfg{};
    arm_cfg.arm_namespace = "/MTMR";
    arm_cfg.dof = 7;
    arm_cfg.nominal_rate_hz = 500;
    arm_cfg.udp.peer_port = peer.bound_port();
    auto arm = std::make_shared<DvrkCrtkArmDriver>(arm_cfg);
    assert(arm->connect());
    assert(arm->enable_servo());

    // Inject contact wrench on peer to verify measured_cf
    peer.inject_external_wrench({1.5f, -2.0f, 3.5f, 0.1f, -0.2f, 0.05f});

    // Run 500 Hz Cartesian servo_cp closed-loop toward target pose
    RobotArmCommand cmd{};
    cmd.safety_gate = true;
    cmd.dof = 7;
    cmd.mode = RobotControlMode::CartesianPose;
    cmd.T_target_base_ee = {
        1.0f, 0.0f, 0.0f, 35.0f,
        0.0f, 1.0f, 0.0f, -22.5f,
        0.0f, 0.0f, 1.0f, 140.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };

    RobotArmState st{};
    const auto period = std::chrono::milliseconds(2); // 500 Hz
    for (int i = 0; i < 60; ++i) {
        cmd.seq_id = static_cast<uint64_t>(i + 1);
        assert(arm->send_command(cmd));
        (void)arm->poll_state(st);
        std::this_thread::sleep_for(period);
    }

    assert(wait_until([&]() {
        if (!arm->poll_state(st)) {
            return false;
        }
        const float dx = st.T_base_ee[3] - 35.0f;
        const float dy = st.T_base_ee[7] - (-22.5f);
        const float dz = st.T_base_ee[11] - 140.0f;
        return std::sqrt(dx * dx + dy * dy + dz * dz) < 0.5f;
    }, std::chrono::milliseconds(250)));

    assert(std::abs(st.external_wrench_6d[0] - 1.5f) < 0.02f);
    assert(std::abs(st.external_wrench_6d[2] - 3.5f) < 0.02f);

    // Freeze test: safety_gate == false must immediately hold position even when target jumps +200 mm!
    const float frozen_x = st.T_base_ee[3];
    const float frozen_y = st.T_base_ee[7];
    const float frozen_z = st.T_base_ee[11];

    RobotArmCommand gated_cmd = cmd;
    gated_cmd.safety_gate = false;
    gated_cmd.T_target_base_ee[3] = 235.0f;
    gated_cmd.T_target_base_ee[7] = 180.0f;
    gated_cmd.T_target_base_ee[11] = 350.0f;

    for (int i = 0; i < 30; ++i) {
        assert(arm->send_command(gated_cmd));
        (void)arm->poll_state(st);
        std::this_thread::sleep_for(period);
    }
    assert(arm->safety_freeze_events() == 30ULL);
    assert(std::abs(st.T_base_ee[3] - frozen_x) < 1.0f);
    assert(std::abs(st.T_base_ee[7] - frozen_y) < 1.0f);
    assert(std::abs(st.T_base_ee[11] - frozen_z) < 1.0f);

    // Also test quick_stop()
    assert(arm->quick_stop());
    assert(wait_until([&]() {
        return arm->poll_state(st) &&
               arm->crtk_operating_state().state == CrtkOperatingState::PAUSED;
    }, std::chrono::milliseconds(200)));

    arm->disconnect();
    peer.stop();
    std::cout << "  -> PASSED: 500 Hz servo_cp/measured_cp converged and safety_gate==false held pose." << std::endl;
}

void test_fault_state_veto() {
    std::cout << "[Test 3] CRTK FAULT State Latching & Command Veto..." << std::endl;

    SimulatedDvrkPeerConfig peer_cfg{};
    peer_cfg.arm_namespace = "/PSM2";
    peer_cfg.dof = 6;
    peer_cfg.publish_rate_hz = 500;
    SimulatedDvrkCrtkPeer peer(peer_cfg);
    assert(peer.start());

    DvrkCrtkArmConfig arm_cfg{};
    arm_cfg.arm_namespace = "/PSM2";
    arm_cfg.dof = 6;
    arm_cfg.udp.peer_port = peer.bound_port();
    auto arm = std::make_shared<DvrkCrtkArmDriver>(arm_cfg);
    assert(arm->connect());
    assert(arm->enable_servo());

    // Inject FAULT on peer
    peer.inject_fault(true);

    RobotArmState st{};
    assert(wait_until([&]() {
        return arm->poll_state(st) && arm->is_faulted();
    }, std::chrono::milliseconds(300)));
    assert(st.operating_state == RobotOperatingState::Faulted);
    assert(st.is_faulted);
    assert(!st.is_ready);
    assert(st.reflex_or_estop_active);

    // Motion commands MUST be vetoed while FAULT is latched
    RobotArmCommand cmd{};
    cmd.safety_gate = true;
    cmd.dof = 6;
    cmd.mode = RobotControlMode::JointPosition;
    cmd.q_target_rad = {0.4f, -0.3f, 0.2f, 0.1f, -0.1f, 0.05f, 0.0f};
    assert(!arm->send_command(cmd));
    assert(arm->fault_veto_events() >= 1ULL);
    assert(!arm->enable_servo()); // Cannot re-enable while faulted

    // Clear fault -> returns to DISABLED, then re-enable succeeds
    peer.inject_fault(false);
    assert(arm->send_state_command(CrtkStateCommand::ClearFault));
    assert(wait_until([&]() {
        return arm->poll_state(st) &&
               !arm->is_faulted() &&
               arm->crtk_operating_state().state == CrtkOperatingState::DISABLED;
    }, std::chrono::milliseconds(300)));

    assert(arm->enable_servo());
    assert(arm->send_command(cmd));

    arm->disconnect();
    peer.stop();
    std::cout << "  -> PASSED: CRTK FAULT vetoed motion and ClearFault recovered cleanly." << std::endl;
}

void test_ros2_crtk_telemetry_sink() {
    std::cout << "[Test 4] Ros2CrtkTelemetrySink Async SPSC Streaming (TRANSFORM/STATUS/IMAGE)..." << std::endl;

    uint16_t rx_port = 0;
    const int rx_fd = open_nonblocking_udp_rx(rx_port);

    const std::string sink_json =
        "{\"topic_prefix\":\"/surgical_core/crtk\",\"bind_ipv4\":\"127.0.0.1\","
        "\"bind_port\":0,\"peer_ipv4\":\"127.0.0.1\",\"peer_port\":" +
        std::to_string(rx_port) + "}";
    auto sink = create_ros2_crtk_sink_from_json(sink_json);
    assert(sink != nullptr);
    assert(sink->sink_name().find("Ros2CrtkTelemetrySink") != std::string::npos);
    assert(sink->start());
    assert(sink->is_running());

    TelemetryTransformPacket tf{};
    tf.timestamp_ns = 1'000'000ULL;
    tf.frame_seq = 101ULL;
    tf.T_matrix[3] = 12.5f;
    tf.T_matrix[7] = -4.25f;
    tf.T_matrix[11] = 88.0f;
    tf.min_sdf_um = 3200;
    tf.registration_residual_um = 145.0f;
    tf.actuation_gate = true;
    assert(sink->publish_transform(tf));

    TelemetryStatusPacket st{};
    st.timestamp_ns = 1'000'500ULL;
    st.frame_seq = 102ULL;
    st.interlock_cause = InterlockCause::NONE;
    st.interlock_cleared = true;
    st.min_tracking_confidence = 0.98f;
    std::snprintf(st.status_message.data(), st.status_message.size(), "CRTK_NOMINAL");
    assert(sink->publish_status(st));

    TelemetryImageSlicePacket img{};
    img.timestamp_ns = 1'001'000ULL;
    img.frame_seq = 103ULL;
    img.width = 16;
    img.height = 16;
    img.channels = 1;
    img.dtype = SensorDType::FLOAT32;
    img.payload_bytes = 16U * 16U * sizeof(float);
    for (uint32_t i = 0; i < 256U; ++i) {
        const float val = (i < 64U) ? 0.92f : 0.10f;
        std::memcpy(img.payload.data() + i * sizeof(float), &val, sizeof(float));
    }
    assert(sink->publish_image_slice(img));

    assert(wait_until([&]() {
        return sink->published_transforms() == 1ULL &&
               sink->published_statuses() == 1ULL &&
               sink->published_image_summaries() == 1ULL;
    }, std::chrono::milliseconds(300)));

    std::vector<std::string> received;
    char buf[2048]{};
    for (int attempt = 0; attempt < 20 && received.size() < 3U; ++attempt) {
        const ssize_t n = ::recvfrom(rx_fd, buf, sizeof(buf) - 1U, 0, nullptr, nullptr);
        if (n > 0) {
            buf[n] = '\0';
            received.emplace_back(buf, static_cast<size_t>(n));
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    assert(received.size() == 3U);
    bool saw_tf = false, saw_st = false, saw_img = false;
    for (const auto& msg : received) {
        if (msg.find("/telemetry/transform") != std::string::npos &&
            msg.find("\"min_sdf_um\":3200") != std::string::npos) {
            saw_tf = true;
        }
        if (msg.find("/telemetry/status") != std::string::npos &&
            msg.find("CRTK_NOMINAL") != std::string::npos) {
            saw_st = true;
        }
        if (msg.find("/telemetry/image_summary") != std::string::npos &&
            msg.find("\"dims\":[16,16,1]") != std::string::npos) {
            saw_img = true;
        }
    }
    assert(saw_tf && saw_st && saw_img);
    assert(sink->dropped_packets() == 0ULL);

    sink->stop();
    ::close(rx_fd);
    std::cout << "  -> PASSED: Ros2CrtkTelemetrySink streamed TRANSFORM, STATUS, and IMAGE summary." << std::endl;
}

void test_malformed_json_fuzzing() {
    std::cout << "[Test 5] Bounded CRTK JSON Parser & Live UDP Malformed Packet Fuzzing..." << std::endl;

    const std::vector<std::string> fuzz_inputs = {
        "",
        "{",
        "{}",
        "null",
        "[]",
        "{\"topic\":\"/PSM1/measured_cp\"}",
        "{\"topic\":\"/PSM1/measured_cp\",\"pos\":[NaN,0,0],\"quat\":[0,0,0,1]}",
        "{\"topic\":\"/PSM1/measured_cp\",\"pos\":[0,0,0],\"quat\":[0,0,0,0]}",
        "{\"topic\":\"/PSM1/measured_cp\",\"pos\":[1e40,0,0],\"quat\":[0,0,0,1]}",
        "{\"topic\":\"/PSM1/measured_cp\",\"pos\":[0,0],\"quat\":[0,0,0,1]}",
        "{\"topic\":\"/PSM1/measured_cp\",\"pos\":[0,0,0,],\"quat\":[0,0,0,1]}",
        "{\"topic\":\"/PSM1/measured_cp\",\"pos\":[0,0,0],\"quat\":[0,0,0,1]} trailing",
        "{\"topic\":\"/PSM1/measured_js\",\"q\":[1,2,3,4,5,6,7,8,9]}",
        "{\"topic\":\"/PSM1/measured_js\",\"q\":[]}",
        "{\"topic\":\"/PSM1/measured_js\",\"seq\":-5,\"q\":[0.1]}",
        "{\"topic\":\"/PSM1/measured_cf\",\"wrench\":[1,2,3]}",
        "{\"topic\":\"/PSM1/operating_state\",\"state\":\"UNKNOWN_STATE\"}",
        "{\"topic\":\"/PSM1/state_command\",\"command\":\"self_destruct\"}",
        "{\"topic\":\"/PSM1/unknown_topic\",\"seq\":1}",
        "{\"topic\":\"/PSM1/operating_state\",\"state\":\"ENABLED\",}",
        "{\"topic\":\"/PSM1/operating_state\",\"nested\":{\"a\":1}}",
        "{\"topic\":\"/PSM1/measured_cp\",\"pos\":[0x10,0,0],\"quat\":[0,0,0,1]}",
        std::string(3000, 'A')
    };

    CrtkPacket pkt{};
    for (const auto& bad : fuzz_inputs) {
        assert(!UdpJsonCrtkTransport::parse_crtk_json(bad, pkt));
    }

    // Valid round-trip check
    CrtkPacket valid{};
    valid.kind = CrtkMessageKind::MeasuredCp;
    valid.seq_id = 42;
    valid.timestamp_ns = 999999ULL;
    valid.T_matrix[3] = 15.0f;
    valid.T_matrix[7] = -8.0f;
    valid.T_matrix[11] = 120.0f;
    std::array<char, 2048> buf{};
    const size_t n = UdpJsonCrtkTransport::format_crtk_json(valid, "/PSM1", buf.data(), buf.size());
    assert(n > 0U);
    CrtkPacket decoded{};
    assert(UdpJsonCrtkTransport::parse_crtk_json(std::string_view(buf.data(), n), decoded));
    assert(decoded.kind == CrtkMessageKind::MeasuredCp);
    assert(decoded.seq_id == 42ULL);
    assert(std::abs(decoded.T_matrix[3] - 15.0f) < 1e-3f);

    // Live UDP socket malformed datagram injection + subsequent valid frame recovery
    UdpJsonCrtkConfig rx_cfg{};
    rx_cfg.arm_namespace = "/PSM1";
    UdpJsonCrtkTransport rx_transport(rx_cfg);
    assert(rx_transport.open());

    const int tx_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    assert(tx_fd >= 0);
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(rx_transport.bound_port());
    assert(::inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr) == 1);

    for (const auto& bad : fuzz_inputs) {
        if (!bad.empty() && bad.size() <= 2048U) {
            (void)::sendto(tx_fd, bad.data(), bad.size(), 0,
                           reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
        }
    }
    (void)::sendto(tx_fd, buf.data(), n, 0,
                   reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));

    assert(wait_until([&]() {
        CrtkPacket out{};
        for (int i = 0; i < 32; ++i) {
            if (rx_transport.recv_packet(out)) {
                return out.seq_id == 42ULL;
            }
        }
        return false;
    }, std::chrono::milliseconds(200)));
    assert(rx_transport.rx_packets_dropped_malformed() >= 10ULL);
    assert(rx_transport.rx_packets_valid() == 1ULL);

    ::close(tx_fd);
    rx_transport.close();
    std::cout << "  -> PASSED: Rejected " << fuzz_inputs.size()
              << " malformed JSON inputs and recovered live UDP stream." << std::endl;
}

void test_heartbeat_dropout_trips_sensor_multiplexer_staleness() {
    std::cout << "[Test 6] >50 ms Heartbeat Dropout Tripping SensorMultiplexerRing Staleness..." << std::endl;

    // Test both DvrkCrtkArmDriver::as_sensor_driver() AND standalone DvrkCrtkSensorDriver
    SimulatedDvrkPeerConfig peer_cfg{};
    peer_cfg.arm_namespace = "/PSM1";
    peer_cfg.dof = 7;
    peer_cfg.publish_rate_hz = 500;
    SimulatedDvrkCrtkPeer peer(peer_cfg);
    assert(peer.start());

    const std::string sensor_json =
        "{\"arm_namespace\":\"/PSM1\",\"modality\":\"OPTICAL_TRACKER_6D\","
        "\"nominal_rate_hz\":500,\"bind_ipv4\":\"127.0.0.1\",\"bind_port\":0,"
        "\"peer_ipv4\":\"127.0.0.1\",\"peer_port\":" +
        std::to_string(peer.bound_port()) + "}";
    auto sensor = create_dvrk_crtk_sensor_from_json(sensor_json);
    assert(sensor != nullptr);

    DvrkCrtkArmConfig arm_cfg{};
    arm_cfg.arm_namespace = "/PSM1";
    arm_cfg.dof = 7;
    arm_cfg.udp.peer_port = peer.bound_port();
    auto arm = std::make_shared<DvrkCrtkArmDriver>(arm_cfg);
    auto arm_sensor = arm->as_sensor_driver(SensorModality::OPTICAL_TRACKER_6D);
    assert(arm_sensor != nullptr);

    SensorMultiplexerRing mux;
    mux.set_slot_max_staleness_ns(50'000'000ULL); // 50 ms watchdog
    assert(mux.register_sensor(0, sensor));
    assert(mux.start_all());

    auto sensor_udp = std::dynamic_pointer_cast<UdpJsonCrtkTransport>(sensor->transport());
    assert(sensor_udp != nullptr && sensor_udp->bound_port() != 0U);
    peer.set_peer_port(sensor_udp->bound_port());

    // Wait for live frames to flow into mux
    assert(wait_until([&]() {
        (void)mux.poll_and_fuse_tick();
        const auto snap = mux.get_fused_snapshot();
        return snap.total_frames_ingested >= 3ULL && !snap.has_stale_critical_sensor;
    }, std::chrono::milliseconds(300)));

    // Inject >50 ms heartbeat dropout
    peer.inject_heartbeat_dropout(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(70));
    (void)mux.poll_and_fuse_tick();
    const auto stale_snap = mux.get_fused_snapshot();
    assert(stale_snap.has_stale_critical_sensor);
    assert((stale_snap.stale_slot_mask & 0x01U) != 0U);
    assert(stale_snap.min_tracking_confidence == 0.0f);

    // Recover heartbeat and verify staleness clears
    peer.inject_heartbeat_dropout(false);
    assert(wait_until([&]() {
        (void)mux.poll_and_fuse_tick();
        const auto rec = mux.get_fused_snapshot();
        return !rec.has_stale_critical_sensor && rec.min_tracking_confidence > 0.5f;
    }, std::chrono::milliseconds(300)));

    // Also verify arm->as_sensor_driver() produces frames and trips staleness on dropout
    mux.stop_all();
    SensorMultiplexerRing arm_mux;
    arm_mux.set_slot_max_staleness_ns(50'000'000ULL);
    assert(arm_mux.register_sensor(1, arm_sensor));
    assert(arm_mux.start_all());
    auto arm_udp = std::dynamic_pointer_cast<UdpJsonCrtkTransport>(arm->transport());
    assert(arm_udp != nullptr);
    peer.set_peer_port(arm_udp->bound_port());

    assert(wait_until([&]() {
        (void)arm_mux.poll_and_fuse_tick();
        const auto s = arm_mux.get_fused_snapshot();
        return s.total_frames_ingested >= 2ULL && !s.has_stale_critical_sensor;
    }, std::chrono::milliseconds(300)));

    peer.inject_heartbeat_dropout(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(70));
    (void)arm_mux.poll_and_fuse_tick();
    const auto arm_stale = arm_mux.get_fused_snapshot();
    assert(arm_stale.has_stale_critical_sensor);
    assert((arm_stale.stale_slot_mask & 0x02U) != 0U);

    arm_mux.stop_all();
    arm->disconnect();
    peer.stop();
    std::cout << "  -> PASSED: >50 ms heartbeat dropout tripped SensorMultiplexerRing staleness on both sensor views." << std::endl;
}

} // namespace

int main() {
    std::cout << "=====================================================================" << std::endl;
    std::cout << "  SurgicalCore: dVRK CRTK & ROS 2 Telemetry Adapter Test Suite       " << std::endl;
    std::cout << "=====================================================================" << std::endl;

    test_crtk_state_machine_disabled_enabled_homed();
    test_500hz_closed_loop_and_safety_gate_freeze();
    test_fault_state_veto();
    test_ros2_crtk_telemetry_sink();
    test_malformed_json_fuzzing();
    test_heartbeat_dropout_trips_sensor_multiplexer_staleness();

    std::cout << "=====================================================================" << std::endl;
    std::cout << "  ALL 6 dVRK CRTK & ROS 2 ADAPTER TESTS PASSED                       " << std::endl;
    std::cout << "=====================================================================" << std::endl;
    return 0;
}
