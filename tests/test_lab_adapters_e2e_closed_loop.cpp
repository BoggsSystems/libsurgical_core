#include "surgical_core/surgical_core.hpp"
#include "surgical_core/robotics/lab_robot_arm_adapters.hpp"
#include "virtual_fpga_bus.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

using SurgicalCore::Benchmark::FpgaBackendPreference;
using SurgicalCore::HalDriverRegistry;
using SurgicalCore::InterlockCause;
using SurgicalCore::ProcedureProfileRunner;
using SurgicalCore::HAL::OpenIgtLinkClientConfig;
using SurgicalCore::HAL::OpenIgtLinkClientDriver;
using SurgicalCore::HAL::OpenIgtLinkServerSink;
using SurgicalCore::HAL::SensorFrameHeader;
using SurgicalCore::HAL::SensorModality;
using SurgicalCore::HAL::SimulatedOpenIgtLinkPeer;
using SurgicalCore::HAL::SimulatedOpenIgtLinkPeerConfig;
using SurgicalCore::Robotics::KukaFriUdpDriver;
using SurgicalCore::Robotics::Ros2CrtkTelemetryConfig;
using SurgicalCore::Robotics::Ros2CrtkTelemetrySink;
using SurgicalCore::Robotics::SimulatedKukaFriPeer;

constexpr const char* kMicroUnetSha256 =
    "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e";

template <typename Pred>
bool wait_until(
    Pred&& pred,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(1500))
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return pred();
}

int bind_udp_rx_socket(uint16_t& out_port) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(0);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return -1;
    }

    socklen_t len = sizeof(addr);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) != 0) {
        ::close(fd);
        return -1;
    }
    out_port = ntohs(addr.sin_port);

    timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 5000;
    (void)::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    return fd;
}

std::string build_e2e_profile_json(
    const std::string& mock_thorlabs_path,
    uint16_t igtl_peer_port,
    uint16_t kuka_peer_port,
    uint32_t sdf_floor_um = 75U)
{
    std::ostringstream oss;
    oss << "{"
        << "\"profile_id\":\"lab_e2e_oct_kuka_igtl\","
        << "\"indication_id\":\"oct_laser_microablation\","
        << "\"display_name\":\"Lab E2E OCT + NDI/OpenIGTLink + KUKA FRI\","
        << "\"badge\":\"LAB-E2E\","
        << "\"schema_version\":\"2.0.0\","
        << "\"specialty\":\"Neuro-Oncology & Micro-Surgery\","
        << "\"sensor_slots\":["
        << "  {"
        << "    \"slot_id\":0,"
        << "    \"driver_id\":\"thorlabs_oct\","
        << "    \"rate_hz\":200,"
        << "    \"dims\":[64,64,64,1],"
        << "    \"voxel_um\":[39.0,39.0,15.0],"
        << "    \"min_confidence\":0.80,"
        << "    \"driver_config\":{"
        << "      \"sdk_library_path\":\"" << mock_thorlabs_path << "\","
        << "      \"device_uri\":\"spectralradar://e2e_0\","
        << "      \"dtype\":\"float32\","
        << "      \"max_dim_x\":64,\"max_dim_y\":64,\"max_dim_z\":64,"
        << "      \"nominal_rate_hz\":200,"
        << "      \"spawn_rx_thread\":true"
        << "    }"
        << "  },"
        << "  {"
        << "    \"slot_id\":1,"
        << "    \"driver_id\":\"openigtlink_client\","
        << "    \"rate_hz\":200,"
        << "    \"min_confidence\":0.85,"
        << "    \"driver_config\":{"
        << "      \"server_host\":\"127.0.0.1\","
        << "      \"server_port\":" << igtl_peer_port << ","
        << "      \"modality\":\"optical_tracker_6d\","
        << "      \"nominal_rate_hz\":200,"
        << "      \"spawn_rx_thread\":true"
        << "    }"
        << "  }"
        << "],"
        << "\"ai_container\":{"
        << "  \"onnx_uri\":\"models/micro_unet3d_64.onnx\","
        << "  \"onnx_sha256\":\"" << kMicroUnetSha256 << "\","
        << "  \"is_synthetic_benchmark_only\":true,"
        << "  \"customer_liability_signoff_id\":\"SC-LAB-E2E-001\""
        << "},"
        << "\"actuator_phys\":["
        << "  {"
        << "    \"phy_id\":2,"
        << "    \"driver_id\":\"kuka_fri_udp\","
        << "    \"pacer_hz\":500,"
        << "    \"max_ch_c_counts\":32000,"
        << "    \"driver_config\":{"
        << "      \"remote_ipv4\":\"127.0.0.1\","
        << "      \"remote_port\":" << kuka_peer_port << ","
        << "      \"pacing_ms\":2"
        << "    }"
        << "  }"
        << "],"
        << "\"fpga_bar0_safety\":{"
        << "  \"max_motion_um\":10000,"
        << "  \"min_sdf_floor_um\":" << sdf_floor_um << ","
        << "  \"watchdog_timeout_ms\":50,"
        << "  \"require_foot_pedal\":true,"
        << "  \"require_ecg_rwave_sync\":false"
        << "}"
        << "}";
    return oss.str();
}

void test_registry_covers_all_lab_adapters() {
    std::cout << "[1/4] Verifying HalDriverRegistry covers all Stage 1-2 lab adapters...\n";

    ProcedureProfileRunner probe_runner;
    (void)probe_runner;

    auto& reg = HalDriverRegistry::instance();
    assert(reg.has_sensor_driver("openigtlink_client"));
    assert(reg.has_sensor_driver("thorlabs_oct"));
    assert(reg.has_sensor_driver("verasonics_us"));
    assert(reg.has_sensor_driver("dvrk_crtk_sensor"));

    assert(reg.has_robot_arm_driver("kuka_fri_udp"));
    assert(reg.has_robot_arm_driver("franka_fci_udp"));
    assert(reg.has_robot_arm_driver("dvrk_crtk"));

    assert(reg.has_telemetry_sink("openigtlink_server"));
    assert(reg.has_telemetry_sink("ros2_crtk_sink"));

    assert(reg.create_sensor_driver("openigtlink_client", "{}") != nullptr);
    assert(reg.create_sensor_driver("thorlabs_oct", "{}") != nullptr);
    assert(reg.create_sensor_driver("verasonics_us", "{}") != nullptr);
    assert(reg.create_sensor_driver("dvrk_crtk_sensor", "{}") != nullptr);
    assert(reg.create_robot_arm_driver("kuka_fri_udp", "{}") != nullptr);
    assert(reg.create_robot_arm_driver("franka_fci_udp", "{}") != nullptr);
    assert(reg.create_robot_arm_driver("dvrk_crtk", "{}") != nullptr);
    assert(reg.create_telemetry_sink("openigtlink_server", "{}") != nullptr);
    assert(reg.create_telemetry_sink("ros2_crtk_sink", "{}") != nullptr);
}

void test_e2e_nominal_and_safety_vetoes() {
    std::cout << "[2/4] Starting simulated NDI/PLUS OpenIGTLink peer & KUKA LBR Med FRI twin...\n";

    SimulatedOpenIgtLinkPeerConfig igtl_cfg{};
    igtl_cfg.bind_ipv4 = "127.0.0.1";
    igtl_cfg.bind_port = 0;
    igtl_cfg.device_name = "NDI_Polaris_0";
    igtl_cfg.auto_stream = true;
    igtl_cfg.stream_rate_hz = 250;
    SimulatedOpenIgtLinkPeer igtl_peer(igtl_cfg);
    assert(igtl_peer.start());
    assert(igtl_peer.bound_port() > 0U);

    SimulatedKukaFriPeer::Config kuka_cfg{};
    kuka_cfg.bind_ipv4 = "127.0.0.1";
    kuka_cfg.bind_port = 0;
    kuka_cfg.pacing_ms = 2;
    kuka_cfg.initial_q_rad = {0.1f, -0.35f, 0.05f, 1.15f, 0.0f, -0.55f, 0.0f};
    SimulatedKukaFriPeer kuka_peer(kuka_cfg);
    assert(kuka_peer.start());
    assert(kuka_peer.bound_port() > 0U);

    // Telemetry Out 1: OpenIGTLink Server Sink + 3D Slicer Client
    auto igtl_sink = HalDriverRegistry::instance().create_telemetry_sink(
        "openigtlink_server",
        "{\"bind_ipv4\":\"127.0.0.1\",\"bind_port\":0,\"device_name\":\"SC200_EE\"}");
    assert(igtl_sink != nullptr);
    assert(igtl_sink->start());
    auto igtl_server = std::dynamic_pointer_cast<OpenIgtLinkServerSink>(igtl_sink);
    assert(igtl_server != nullptr);
    assert(igtl_server->bound_port() > 0U);

    OpenIgtLinkClientConfig slicer_cfg{};
    slicer_cfg.server_host = "127.0.0.1";
    slicer_cfg.server_port = igtl_server->bound_port();
    slicer_cfg.modality = SensorModality::OCT_VOLUMETRIC;
    slicer_cfg.spawn_rx_thread = false;
    OpenIgtLinkClientDriver slicer_rx(slicer_cfg);
    assert(slicer_rx.start());
    assert(wait_until([&] { return igtl_server->connected_client_count() == 1U; }));

    // Telemetry Out 2: ROS 2 / CRTK UDP Sink + Local Subscriber
    uint16_t crtk_sub_port = 0;
    const int crtk_rx_fd = bind_udp_rx_socket(crtk_sub_port);
    assert(crtk_rx_fd >= 0 && crtk_sub_port > 0U);

    std::ostringstream crtk_cfg;
    crtk_cfg << "{\"peer_ipv4\":\"127.0.0.1\",\"peer_port\":" << crtk_sub_port
             << ",\"topic_prefix\":\"/surgical_core\"}";
    auto crtk_sink_base = HalDriverRegistry::instance().create_telemetry_sink(
        "ros2_crtk_sink", crtk_cfg.str());
    assert(crtk_sink_base != nullptr);
    assert(crtk_sink_base->start());
    auto crtk_sink = std::dynamic_pointer_cast<Ros2CrtkTelemetrySink>(crtk_sink_base);
    assert(crtk_sink != nullptr);

    // Arm ProcedureProfileRunner from JSON via HalDriverRegistry
    ProcedureProfileRunner runner(FpgaBackendPreference::Virtual);
    const std::string profile_json = build_e2e_profile_json(
        MOCK_SPECTRALRADAR_PATH, igtl_peer.bound_port(), kuka_peer.bound_port(), 75U);

    std::string err;
    assert(runner.load_profile_json(profile_json, err));
    if (!runner.configure_and_arm(err)) {
        std::cerr << "configure_and_arm failed: " << err << "\n";
        assert(false);
    }
    assert(runner.robot_arm_driver() != nullptr);
    assert(runner.robot_arm_driver()->is_connected());
    assert(runner.add_telemetry_sink(igtl_sink));
    assert(runner.add_telemetry_sink(crtk_sink_base));

    assert(igtl_peer.wait_for_client(1000U));

    std::cout << "[3/4] Running nominal closed-loop ticks (Thorlabs OCT + OpenIGTLink + ONNX + KUKA FRI)...\n";

    // Prime until both live async streams have populated initial frames
    bool primed = wait_until([&] {
        double l = 0.0, o = 0.0;
        int32_t sdf = 0;
        return runner.step_closed_loop_tick(&l, &o, &sdf);
    });
    assert(primed);

    int32_t last_sdf_um = 0;
    for (int i = 0; i < 4; ++i) {
        double loop_ms = 0.0, onnx_ms = 0.0;
        int32_t min_sdf = 0;
        assert(runner.step_closed_loop_tick(&loop_ms, &onnx_ms, &min_sdf));
        last_sdf_um = min_sdf;
        assert(min_sdf > 75);
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }

    assert(wait_until([&] {
        return kuka_peer.rx_command_count() > 0ULL && kuka_peer.last_rx_safety_gate();
    }));

    // Verify OpenIGTLink telemetry out received TRANSFORM, IMAGE slice, and NOMINAL STATUS
    bool saw_igtl_tf = false;
    bool saw_igtl_img = false;
    bool saw_igtl_nominal = false;
    assert(wait_until([&] {
        SensorFrameHeader hdr{};
        while (slicer_rx.poll_next_frame(hdr)) {
            if (hdr.modality == SensorModality::OPTICAL_TRACKER_6D) {
                saw_igtl_tf = true;
            } else if (hdr.modality == SensorModality::OCT_VOLUMETRIC &&
                       hdr.dims[0] == 64U && hdr.dims[1] == 64U) {
                saw_igtl_img = true;
            }
        }
        SurgicalCore::HAL::IgtlCodec::IgtlStatus st{};
        while (slicer_rx.poll_next_status(st)) {
            if (st.code == 1U && std::string_view(st.status_text.data()) == "NOMINAL") {
                saw_igtl_nominal = true;
            }
        }
        return saw_igtl_tf && saw_igtl_img && saw_igtl_nominal;
    }));

    // Verify CRTK UDP subscriber received transform, status, and image_summary
    bool saw_crtk_tf = false;
    bool saw_crtk_st = false;
    bool saw_crtk_img = false;
    char udp_buf[2048]{};
    assert(wait_until([&] {
        const ssize_t n = ::recvfrom(crtk_rx_fd, udp_buf, sizeof(udp_buf) - 1U, 0, nullptr, nullptr);
        if (n > 0) {
            udp_buf[n] = '\0';
            std::string_view msg(udp_buf, static_cast<size_t>(n));
            if (msg.find("/telemetry/transform") != std::string_view::npos) saw_crtk_tf = true;
            if (msg.find("/telemetry/status") != std::string_view::npos &&
                msg.find("NOMINAL") != std::string_view::npos) saw_crtk_st = true;
            if (msg.find("/telemetry/image_summary") != std::string_view::npos &&
                msg.find("\"dims\":[64,64,1]") != std::string_view::npos) saw_crtk_img = true;
        }
        return saw_crtk_tf && saw_crtk_st && saw_crtk_img;
    }));

    std::cout << "  -> Nominal closed-loop verified (last_sdf_um=" << last_sdf_um
              << ", kuka_cmds=" << kuka_peer.rx_command_count() << ")\n";

    // Scenario 2: d_SDF Safety Floor Breach Veto
    std::cout << "[4/4] Verifying d_SDF SAF-01 floor veto and >50 ms OpenIGTLink dropout veto...\n";
    runner.set_safety_floor_um(50000U); // Exceeds actual clearance -> trips SDF_FLOOR_BREACH
    {
        double loop_ms = 0.0, onnx_ms = 0.0;
        int32_t min_sdf = 0;
        const bool ok = runner.step_closed_loop_tick(&loop_ms, &onnx_ms, &min_sdf);
        assert(!ok);
    }
    assert(wait_until([&] { return !kuka_peer.last_rx_safety_gate(); }));

    bool saw_igtl_sdf_veto = false;
    assert(wait_until([&] {
        SensorFrameHeader hdr{};
        while (slicer_rx.poll_next_frame(hdr)) {}
        SurgicalCore::HAL::IgtlCodec::IgtlStatus st{};
        while (slicer_rx.poll_next_status(st)) {
            if (st.code != 1U &&
                std::string_view(st.error_name.data()) == "INTERLOCK" &&
                std::string_view(st.status_text.data()) == "SDF_FLOOR_BREACH") {
                saw_igtl_sdf_veto = true;
            }
        }
        return saw_igtl_sdf_veto;
    }));

    bool saw_crtk_sdf_veto = false;
    assert(wait_until([&] {
        const ssize_t n = ::recvfrom(crtk_rx_fd, udp_buf, sizeof(udp_buf) - 1U, 0, nullptr, nullptr);
        if (n > 0) {
            udp_buf[n] = '\0';
            std::string_view msg(udp_buf, static_cast<size_t>(n));
            if (msg.find("SDF_FLOOR_BREACH") != std::string_view::npos &&
                msg.find("\"cleared\":false") != std::string_view::npos) {
                saw_crtk_sdf_veto = true;
            }
        }
        return saw_crtk_sdf_veto;
    }));

    // Scenario 3: >50 ms OpenIGTLink/NDI Tracker Dropout on fresh nominal arming
    runner.clear_telemetry_sinks();
    if (auto arm = runner.robot_arm_driver()) {
        arm->disconnect();
    }

    SimulatedKukaFriPeer kuka_peer2(kuka_cfg);
    assert(kuka_peer2.start());

    ProcedureProfileRunner runner2(FpgaBackendPreference::Virtual);
    const std::string profile_json2 = build_e2e_profile_json(
        MOCK_SPECTRALRADAR_PATH, igtl_peer.bound_port(), kuka_peer2.bound_port(), 75U);
    assert(runner2.load_profile_json(profile_json2, err));
    assert(runner2.configure_and_arm(err));
    assert(runner2.add_telemetry_sink(igtl_sink));
    assert(runner2.add_telemetry_sink(crtk_sink_base));

    assert(wait_until([&] {
        double l = 0.0, o = 0.0;
        int32_t sdf = 0;
        return runner2.step_closed_loop_tick(&l, &o, &sdf);
    }));
    assert(wait_until([&] { return kuka_peer2.last_rx_safety_gate(); }));

    // Pause NDI/OpenIGTLink stream > 50 ms watchdog TTL
    igtl_peer.set_stream_paused(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    {
        double loop_ms = 0.0, onnx_ms = 0.0;
        int32_t min_sdf = 0;
        const bool ok = runner2.step_closed_loop_tick(&loop_ms, &onnx_ms, &min_sdf);
        assert(!ok);
    }
    assert(wait_until([&] { return !kuka_peer2.last_rx_safety_gate(); }));

    bool saw_igtl_stale_veto = false;
    assert(wait_until([&] {
        SensorFrameHeader hdr{};
        while (slicer_rx.poll_next_frame(hdr)) {}
        SurgicalCore::HAL::IgtlCodec::IgtlStatus st{};
        while (slicer_rx.poll_next_status(st)) {
            const std::string_view err_name(st.error_name.data());
            const std::string_view txt(st.status_text.data());
            if (st.code != 1U &&
                (err_name == "STALE_SENSOR" ||
                 txt.find("OPTICAL_FIBER_BREAK") != std::string_view::npos ||
                 txt.find("STALE") != std::string_view::npos)) {
                saw_igtl_stale_veto = true;
            }
        }
        return saw_igtl_stale_veto;
    }));

    bool saw_crtk_stale_veto = false;
    assert(wait_until([&] {
        const ssize_t n = ::recvfrom(crtk_rx_fd, udp_buf, sizeof(udp_buf) - 1U, 0, nullptr, nullptr);
        if (n > 0) {
            udp_buf[n] = '\0';
            std::string_view msg(udp_buf, static_cast<size_t>(n));
            if (msg.find("\"stale\":true") != std::string_view::npos &&
                msg.find("\"cleared\":false") != std::string_view::npos) {
                saw_crtk_stale_veto = true;
            }
        }
        return saw_crtk_stale_veto;
    }));

    runner2.clear_telemetry_sinks();
    if (auto arm2 = runner2.robot_arm_driver()) {
        arm2->disconnect();
    }
    slicer_rx.stop();
    crtk_sink->stop();
    igtl_server->stop();
    ::close(crtk_rx_fd);
    kuka_peer2.stop();
    kuka_peer.stop();
    igtl_peer.stop();
}

} // namespace

int main() {
    test_registry_covers_all_lab_adapters();
    test_e2e_nominal_and_safety_vetoes();
    std::cout << "ALL E2E LAB ADAPTER CLOSED-LOOP TESTS PASSED!\n";
    return 0;
}
