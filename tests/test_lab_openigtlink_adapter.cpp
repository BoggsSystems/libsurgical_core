#include "lab_adapters/openigtlink_driver.hpp"
#include "lab_adapters/openigtlink_simulator.hpp"
#include "sensor_multiplexer_ring.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace SurgicalCore::HAL;

namespace {

template <typename Pred>
bool wait_until(Pred&& pred, uint32_t timeout_ms = 1000U) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return pred();
}

void test_codec_primitives() {
    std::cout << "[1/6] Testing OpenIGTLink v2/v3 wire codec, ECMA-182 CRC-64 & 32.32 timestamps...\n";

    // Official ECMA-182 CRC-64 check vector for ASCII "123456789"
    const uint8_t check_vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const uint64_t crc_check = IgtlCodec::ecma182_crc64(check_vec, sizeof(check_vec));
    assert(crc_check == 0x6C40DF5F0B497347ULL);
    assert(IgtlCodec::ecma182_crc64(nullptr, 0U) == 0ULL);

    // 32.32 fixed-point timestamp round-trip
    const uint64_t ns_in = 1'735'000'123ULL * 1'000'000'000ULL + 500'000'000ULL;
    const uint64_t igtl_ts = IgtlCodec::ns_to_igtl_timestamp(ns_in);
    assert((igtl_ts >> 32) == 1'735'000'123ULL);
    assert((igtl_ts & 0xFFFFFFFFULL) == 0x80000000ULL);
    const uint64_t ns_out = IgtlCodec::igtl_timestamp_to_ns(igtl_ts);
    assert(ns_out == ns_in);

    // Arbitrary nanosecond precision within +/- 1 ns
    const uint64_t ns_arb = 42'123'456'789ULL;
    const uint64_t ns_arb_rt = IgtlCodec::igtl_timestamp_to_ns(IgtlCodec::ns_to_igtl_timestamp(ns_arb));
    assert(ns_arb_rt >= ns_arb - 1ULL && ns_arb_rt <= ns_arb + 1ULL);

    // 58-byte header encode/decode + TRANSFORM col-wise <-> row-major
    const std::array<float, 16> T_expected = {
        0.0f, -1.0f, 0.0f, 12.5f,
        1.0f,  0.0f, 0.0f, -4.25f,
        0.0f,  0.0f, 1.0f, 108.75f,
        0.0f,  0.0f, 0.0f, 1.0f
    };
    uint8_t frame[IgtlCodec::kHeaderSize + IgtlCodec::kTransformBodySize]{};
    assert(IgtlCodec::encode_transform_body(frame + IgtlCodec::kHeaderSize, T_expected));
    const size_t total = IgtlCodec::finalize_frame(
        frame, sizeof(frame), IgtlCodec::kVersionV1V2,
        "TRANSFORM", "NDI_Tool_A", igtl_ts, IgtlCodec::kTransformBodySize);
    assert(total == 106U);

    IgtlCodec::IgtlHeader dec_hdr{};
    assert(IgtlCodec::decode_header(frame, dec_hdr));
    assert(dec_hdr.version == IgtlCodec::kVersionV1V2);
    assert(std::string(dec_hdr.device_type.data()) == "TRANSFORM");
    assert(std::string(dec_hdr.device_name.data()) == "NDI_Tool_A");
    assert(dec_hdr.body_size == IgtlCodec::kTransformBodySize);
    assert(dec_hdr.timestamp_raw == igtl_ts);
    assert(IgtlCodec::ecma182_crc64(frame + IgtlCodec::kHeaderSize, dec_hdr.body_size) == dec_hdr.crc);

    std::array<float, 16> T_decoded{};
    assert(IgtlCodec::decode_transform_body(
        frame + IgtlCodec::kHeaderSize, dec_hdr.body_size, T_decoded));
    for (size_t i = 0; i < 16U; ++i) {
        assert(std::fabs(T_decoded[i] - T_expected[i]) < 1.0e-6f);
    }

    // 70-byte standard TDATA element decoding check
    std::array<uint8_t, 70U> tdata70{};
    std::memcpy(tdata70.data(), "PolarisTool0", 12);
    tdata70[20] = 2U; // 6D
    assert(IgtlCodec::encode_transform_body(tdata70.data() + 22U, T_expected));
    std::array<IgtlCodec::IgtlTransform, IgtlCodec::kMaxTDataTools> tools{};
    size_t tool_count = 0U;
    assert(IgtlCodec::decode_tdata_body(tdata70.data(), tdata70.size(), tools, tool_count));
    assert(tool_count == 1U);
    assert(std::string(tools[0].tool_name.data()) == "PolarisTool0");
    assert(std::fabs(tools[0].matrix_row_major[3] - 12.5f) < 1.0e-6f);
}

void test_nominal_transform_tdata_image_status() {
    std::cout << "[2/6] Testing nominal TRANSFORM (v2 & v3), TDATA, IMAGE (8-slab), and STATUS over TCP...\n";

    SimulatedOpenIgtLinkPeerConfig peer_cfg{};
    peer_cfg.bind_ipv4 = "127.0.0.1";
    peer_cfg.bind_port = 0;
    peer_cfg.device_name = "NDI_Polaris_0";
    SimulatedOpenIgtLinkPeer peer(peer_cfg);
    assert(peer.start());
    assert(peer.bound_port() > 0U);

    const std::string json_cfg =
        "{\"server_host\":\"127.0.0.1\",\"server_port\":" +
        std::to_string(peer.bound_port()) +
        ",\"modality\":\"OPTICAL_TRACKER_6D\",\"nominal_rate_hz\":120,"
        "\"max_image_bytes\":262144,\"target_tool_index\":1}";
    auto client = create_openigtlink_client_from_json(json_cfg);
    assert(client != nullptr);
    assert(client->start());
    assert(peer.wait_for_client(1000U));

    // 1. Nominal TRANSFORM (v2)
    const std::array<float, 16> T1 = {
        1.0f, 0.0f, 0.0f, 25.0f,
        0.0f, 1.0f, 0.0f, -15.5f,
        0.0f, 0.0f, 1.0f, 300.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    assert(peer.send_transform("NDI_Polaris_0", T1, 1'000'000'000ULL, IgtlCodec::kVersionV1V2));

    SensorFrameHeader hdr{};
    assert(wait_until([&] { return client->poll_next_frame(hdr); }));
    assert(hdr.modality == SensorModality::OPTICAL_TRACKER_6D);
    assert(hdr.hw_timestamp_ns == 1'000'000'000ULL);
    assert(std::fabs(hdr.T_sensor_to_world[3] - 25.0f) < 1.0e-5f);
    assert(std::fabs(hdr.T_sensor_to_world[7] - (-15.5f)) < 1.0e-5f);
    assert(std::fabs(hdr.T_sensor_to_world[11] - 300.0f) < 1.0e-5f);

    // 2. OpenIGTLink v3 (version == 2 with 12-byte extended header) TRANSFORM
    const std::array<float, 16> T2 = {
        1.0f, 0.0f, 0.0f, 25.5f,
        0.0f, 1.0f, 0.0f, -15.5f,
        0.0f, 0.0f, 1.0f, 300.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    assert(peer.send_transform("NDI_Polaris_0", T2, 1'010'000'000ULL, IgtlCodec::kVersionV3));
    assert(wait_until([&] { return client->poll_next_frame(hdr); }));
    assert(std::fabs(hdr.T_sensor_to_world[3] - 25.5f) < 1.0e-5f);
    assert(std::fabs(hdr.pose_delta_um[0] - 500.0f) < 1.0e-2f);

    // 3. TDATA (3 tools * 48 bytes), target_tool_index == 1
    std::vector<std::array<float, 16>> tools_tx(3);
    for (size_t k = 0; k < 3U; ++k) {
        tools_tx[k] = {
            1.0f, 0.0f, 0.0f, static_cast<float>((k + 1U) * 10.0),
            0.0f, 1.0f, 0.0f, static_cast<float>((k + 1U) * 20.0),
            0.0f, 0.0f, 1.0f, static_cast<float>((k + 1U) * 30.0),
            0.0f, 0.0f, 0.0f, 1.0f
        };
    }
    assert(peer.send_tdata("NDI_Multi", tools_tx, 1'020'000'000ULL));
    assert(wait_until([&] { return client->poll_next_frame(hdr); }));
    assert(std::fabs(hdr.T_sensor_to_world[3] - 20.0f) < 1.0e-5f);
    assert(std::fabs(hdr.T_sensor_to_world[7] - 40.0f) < 1.0e-5f);
    assert(std::fabs(hdr.T_sensor_to_world[11] - 60.0f) < 1.0e-5f);

    std::array<IgtlCodec::IgtlTransform, IgtlCodec::kMaxTDataTools> tdata_snap{};
    const size_t n_tools = client->copy_latest_tdata(tdata_snap);
    assert(n_tools == 3U);
    assert(std::fabs(tdata_snap[2].matrix_row_major[3] - 30.0f) < 1.0e-5f);

    // 4. STATUS message
    assert(peer.send_status("NDI_Polaris_0",
                            static_cast<uint16_t>(IgtlCodec::StatusCode::STATUS_OK),
                            0x1234ULL,
                            "POLARIS_OK",
                            "Tracking nominal",
                            1'030'000'000ULL));
    IgtlCodec::IgtlStatus st{};
    assert(wait_until([&] { return client->poll_next_status(st); }));
    assert(st.code == static_cast<uint16_t>(IgtlCodec::StatusCode::STATUS_OK));
    assert(st.sub_code == 0x1234ULL);
    assert(std::string(st.error_name.data()) == "POLARIS_OK");
    assert(std::string(st.status_text.data()) == "Tracking nominal");

    // 5. IMAGE (10 consecutive volumes to exercise 8-slab wraparound)
    constexpr uint16_t W = 16, H = 16, D = 4;
    std::vector<float> voxels(static_cast<size_t>(W) * H * D, 0.0f);
    for (uint32_t seq = 0; seq < 10U; ++seq) {
        for (size_t i = 0; i < voxels.size(); ++i) {
            voxels[i] = static_cast<float>(seq) + static_cast<float>(i) * 0.001f;
        }
        assert(peer.send_image(
            "PLUS_US_3D", W, H, D, 1U, SensorDType::FLOAT32,
            {0.039f, 0.039f, 0.015f}, T1,
            voxels.data(), voxels.size() * sizeof(float),
            1'040'000'000ULL + seq * 1'000'000ULL,
            static_cast<uint8_t>(IgtlCodec::ImageEndian::BIG)));
        assert(wait_until([&] { return client->poll_next_frame(hdr); }));
        assert(hdr.modality == SensorModality::ULTRASOUND_3D_PA);
        assert(hdr.dims[0] == W && hdr.dims[1] == H && hdr.dims[2] == D && hdr.dims[3] == 1U);
        assert(hdr.data_bytes == voxels.size() * sizeof(float));
        assert(hdr.zero_copy_data_ptr != nullptr);
        assert(std::fabs(hdr.voxel_um[0] - 39.0f) < 0.05f);
        assert(std::fabs(hdr.voxel_um[2] - 15.0f) < 0.05f);
        const auto* rx_vox = static_cast<const float*>(hdr.zero_copy_data_ptr);
        assert(std::fabs(rx_vox[0] - static_cast<float>(seq)) < 1.0e-5f);
        assert(std::fabs(rx_vox[100] - (static_cast<float>(seq) + 0.1f)) < 1.0e-5f);
    }

    assert(client->dropped_packets() == 0ULL);
    client->stop();
    peer.stop();
}

void test_split_tcp_and_fault_fuzzing() {
    std::cout << "[3/6] Testing split TCP reads, corrupted CRC-64 drop, oversized body_size cap, and NaN rejection...\n";

    SimulatedOpenIgtLinkPeer peer;
    assert(peer.start());

    OpenIgtLinkClientConfig ccfg{};
    ccfg.server_host    = "127.0.0.1";
    ccfg.server_port    = peer.bound_port();
    ccfg.modality       = SensorModality::OPTICAL_TRACKER_6D;
    ccfg.max_image_bytes = 16U * 1024U;
    ccfg.max_body_bytes  = 16U * 1024U + 128U; // Tight cap to test oversized body rejection
    OpenIgtLinkClientDriver client(ccfg);
    assert(client.start());
    assert(peer.wait_for_client(1000U));

    // A. Split TCP read (7-byte chunks across header & body)
    const std::array<float, 16> T_split = {
        1.0f, 0.0f, 0.0f, 77.7f,
        0.0f, 1.0f, 0.0f, 88.8f,
        0.0f, 0.0f, 1.0f, 99.9f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    std::vector<uint8_t> split_pkt(IgtlCodec::kHeaderSize + IgtlCodec::kTransformBodySize, 0U);
    assert(IgtlCodec::encode_transform_body(split_pkt.data() + IgtlCodec::kHeaderSize, T_split));
    assert(IgtlCodec::finalize_frame(
        split_pkt.data(), split_pkt.size(), IgtlCodec::kVersionV1V2,
        "TRANSFORM", "SplitTool", IgtlCodec::ns_to_igtl_timestamp(2'000'000'000ULL),
        IgtlCodec::kTransformBodySize) == split_pkt.size());

    assert(peer.send_split_packet(split_pkt, 7U, 200U));
    SensorFrameHeader hdr{};
    assert(wait_until([&] { return client.poll_next_frame(hdr); }));
    assert(std::fabs(hdr.T_sensor_to_world[3] - 77.7f) < 1.0e-5f);
    assert(client.dropped_packets() == 0ULL);

    // B. Corrupted CRC-64 drop
    std::vector<uint8_t> bad_crc_pkt = split_pkt;
    bad_crc_pkt[57] ^= 0x01U; // Flip LSB of CRC-64 in header
    assert(peer.send_raw_bytes(bad_crc_pkt.data(), bad_crc_pkt.size()));
    assert(wait_until([&] {
        (void)client.drain_socket_nonblocking();
        return client.crc_error_drops() == 1ULL;
    }));
    assert(!client.poll_next_frame(hdr));

    // C. Oversized body_size cap + stream resynchronization
    const size_t oversized_len = ccfg.max_body_bytes + 512U;
    std::vector<uint8_t> oversized_hdr(IgtlCodec::kHeaderSize, 0U);
    IgtlCodec::encode_header(
        oversized_hdr.data(), IgtlCodec::kVersionV1V2,
        "IMAGE", "HugeVol", 0ULL, oversized_len, 0ULL);
    assert(peer.send_raw_bytes(oversized_hdr.data(), oversized_hdr.size()));
    std::vector<uint8_t> junk_body(oversized_len, 0x5AU);
    assert(peer.send_raw_bytes(junk_body.data(), junk_body.size()));
    // Immediately follow with valid TRANSFORM to prove TCP stream resynchronizes
    assert(peer.send_raw_bytes(split_pkt.data(), split_pkt.size()));

    assert(wait_until([&] { return client.poll_next_frame(hdr); }));
    assert(client.oversized_drops() == 1ULL);
    assert(std::fabs(hdr.T_sensor_to_world[3] - 77.7f) < 1.0e-5f);

    // D. NaN and +Inf matrix rejection (with valid CRC-64!)
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    const float pinf = std::numeric_limits<float>::infinity();

    std::array<float, 16> T_nan = T_split;
    T_nan[3] = qnan;
    std::vector<uint8_t> nan_pkt(IgtlCodec::kHeaderSize + IgtlCodec::kTransformBodySize, 0U);
    // Bypass encode_transform_body's NaN guard to construct a wire-level NaN packet with valid CRC-64
    std::memcpy(nan_pkt.data() + IgtlCodec::kHeaderSize, split_pkt.data() + IgtlCodec::kHeaderSize, IgtlCodec::kTransformBodySize);
    const uint32_t nan_bits = [&]() {
        uint32_t b = 0;
        std::memcpy(&b, &qnan, sizeof(b));
        return b;
    }();
    nan_pkt[IgtlCodec::kHeaderSize + 36U] = static_cast<uint8_t>((nan_bits >> 24) & 0xFFU);
    nan_pkt[IgtlCodec::kHeaderSize + 37U] = static_cast<uint8_t>((nan_bits >> 16) & 0xFFU);
    nan_pkt[IgtlCodec::kHeaderSize + 38U] = static_cast<uint8_t>((nan_bits >> 8) & 0xFFU);
    nan_pkt[IgtlCodec::kHeaderSize + 39U] = static_cast<uint8_t>(nan_bits & 0xFFU);
    assert(IgtlCodec::finalize_frame(
        nan_pkt.data(), nan_pkt.size(), IgtlCodec::kVersionV1V2,
        "TRANSFORM", "NanTool", 0ULL, IgtlCodec::kTransformBodySize) == nan_pkt.size());
    assert(peer.send_raw_bytes(nan_pkt.data(), nan_pkt.size()));

    // +Inf in 2nd tool of TDATA
    std::vector<uint8_t> inf_tdata(IgtlCodec::kHeaderSize + 96U, 0U);
    std::memcpy(inf_tdata.data() + IgtlCodec::kHeaderSize, split_pkt.data() + IgtlCodec::kHeaderSize, 48U);
    std::memcpy(inf_tdata.data() + IgtlCodec::kHeaderSize + 48U, split_pkt.data() + IgtlCodec::kHeaderSize, 48U);
    const uint32_t inf_bits = [&]() {
        uint32_t b = 0;
        std::memcpy(&b, &pinf, sizeof(b));
        return b;
    }();
    inf_tdata[IgtlCodec::kHeaderSize + 48U + 0U] = static_cast<uint8_t>((inf_bits >> 24) & 0xFFU);
    inf_tdata[IgtlCodec::kHeaderSize + 48U + 1U] = static_cast<uint8_t>((inf_bits >> 16) & 0xFFU);
    inf_tdata[IgtlCodec::kHeaderSize + 48U + 2U] = static_cast<uint8_t>((inf_bits >> 8) & 0xFFU);
    inf_tdata[IgtlCodec::kHeaderSize + 48U + 3U] = static_cast<uint8_t>(inf_bits & 0xFFU);
    assert(IgtlCodec::finalize_frame(
        inf_tdata.data(), inf_tdata.size(), IgtlCodec::kVersionV1V2,
        "TDATA", "InfTools", 0ULL, 96U) == inf_tdata.size());
    assert(peer.send_raw_bytes(inf_tdata.data(), inf_tdata.size()));

    assert(wait_until([&] {
        (void)client.drain_socket_nonblocking();
        return client.nan_matrix_drops() == 2ULL;
    }));
    assert(!client.poll_next_frame(hdr));

    client.stop();
    peer.stop();
}

void test_multiplexer_staleness_watchdog() {
    std::cout << "[4/6] Testing >50 ms TCP stall tripping SensorMultiplexerRing staleness...\n";

    SimulatedOpenIgtLinkPeerConfig pcfg{};
    pcfg.auto_stream    = true;
    pcfg.stream_rate_hz = 100U; // 10 ms nominal period
    pcfg.device_name    = "NDI_Live";
    SimulatedOpenIgtLinkPeer peer(pcfg);
    assert(peer.start());

    OpenIgtLinkClientConfig ccfg{};
    ccfg.server_host = "127.0.0.1";
    ccfg.server_port = peer.bound_port();
    ccfg.modality    = SensorModality::OPTICAL_TRACKER_6D;
    auto client = std::make_shared<OpenIgtLinkClientDriver>(ccfg);

    SensorMultiplexerRing mux;
    assert(mux.register_sensor(0U, client));
    assert(mux.get_slot_max_staleness_ns(0U) == SensorMultiplexerRing::kDefaultMaxStalenessNs); // 50 ms
    assert(mux.start_all());
    assert(peer.wait_for_client(1000U));

    // Wait for nominal fresh fused snapshot
    assert(wait_until([&] {
        mux.poll_and_fuse_tick();
        const auto snap = mux.get_fused_snapshot();
        return snap.active_slot_count == 1U && !snap.has_stale_critical_sensor;
    }));

    auto snap_ok = mux.get_fused_snapshot();
    assert(!snap_ok.has_stale_critical_sensor);
    assert(snap_ok.stale_slot_mask == 0U);
    assert(snap_ok.min_tracking_confidence > 0.9f);

    // Inject >50 ms stall
    peer.set_stream_paused(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(70));
    mux.poll_and_fuse_tick();
    auto snap_stale = mux.get_fused_snapshot();
    assert(snap_stale.has_stale_critical_sensor);
    assert((snap_stale.stale_slot_mask & 0x01U) != 0U);
    assert(snap_stale.min_tracking_confidence == 0.0f);

    // Resume stream and confirm recovery
    peer.set_stream_paused(false);
    assert(wait_until([&] {
        mux.poll_and_fuse_tick();
        const auto snap = mux.get_fused_snapshot();
        return snap.active_slot_count == 1U && !snap.has_stale_critical_sensor;
    }));

    mux.stop_all();
    peer.stop();
}

void test_server_sink_streaming() {
    std::cout << "[5/6] Testing OpenIgtLinkServerSink streaming TRANSFORM/STATUS/IMAGE to TCP client...\n";

    auto sink = create_openigtlink_server_from_json(
        "{\"bind_ipv4\":\"127.0.0.1\",\"bind_port\":0,\"device_name\":\"SC200_Telemetry\"}");
    assert(sink != nullptr);
    assert(sink->start());
    assert(sink->is_running());
    assert(sink->bound_port() > 0U);

    // Connect OpenIgtLinkClientDriver as 3D Slicer / PLUS TCP client
    OpenIgtLinkClientConfig ccfg{};
    ccfg.server_host = "127.0.0.1";
    ccfg.server_port = sink->bound_port();
    ccfg.modality    = SensorModality::OCT_VOLUMETRIC;
    OpenIgtLinkClientDriver rx_client(ccfg);
    assert(rx_client.start());
    assert(wait_until([&] { return sink->connected_client_count() == 1U; }));

    // 1. Publish TRANSFORM
    TelemetryTransformPacket tx_xf{};
    tx_xf.timestamp_ns = 3'000'000'000ULL;
    tx_xf.frame_seq    = 1ULL;
    std::memcpy(tx_xf.device_name.data(), "SC200_EE", 9);
    tx_xf.T_matrix = {
        1.0f, 0.0f, 0.0f, 5.25f,
        0.0f, 1.0f, 0.0f, -2.5f,
        0.0f, 0.0f, 1.0f, 44.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    assert(sink->publish_transform(tx_xf));

    SensorFrameHeader rx_hdr{};
    assert(wait_until([&] { return rx_client.poll_next_frame(rx_hdr); }));
    assert(rx_hdr.modality == SensorModality::OPTICAL_TRACKER_6D);
    assert(std::fabs(rx_hdr.T_sensor_to_world[3] - 5.25f) < 1.0e-5f);
    assert(std::fabs(rx_hdr.T_sensor_to_world[7] - (-2.5f)) < 1.0e-5f);
    assert(std::fabs(rx_hdr.T_sensor_to_world[11] - 44.0f) < 1.0e-5f);

    // 2. Publish STATUS
    TelemetryStatusPacket tx_st{};
    tx_st.timestamp_ns      = 3'010'000'000ULL;
    tx_st.interlock_cause   = InterlockCause::SDF_FLOOR_BREACH;
    tx_st.interlock_cleared = false;
    tx_st.has_stale_sensor  = false;
    std::memcpy(tx_st.status_message.data(), "SDF_SAFETY_CLAMP", 17);
    assert(sink->publish_status(tx_st));

    IgtlCodec::IgtlStatus rx_st{};
    assert(wait_until([&] { return rx_client.poll_next_status(rx_st); }));
    assert(rx_st.code == static_cast<uint16_t>(IgtlCodec::StatusCode::STATUS_DISABLED));
    assert(std::string(rx_st.error_name.data()) == "INTERLOCK");
    assert(std::string(rx_st.status_text.data()) == "SDF_SAFETY_CLAMP");

    // 3. Publish IMAGE slice (64x64 FLOAT32 extracted from snapshot)
    std::vector<float> slice_vox(64U * 64U, 0.0f);
    for (size_t i = 0; i < slice_vox.size(); ++i) {
        slice_vox[i] = static_cast<float>(i) * 0.25f;
    }
    FusedMultimodalSnapshot snap{};
    snap.has_volumetric_frame                 = true;
    snap.primary_volume.hw_timestamp_ns       = 3'020'000'000ULL;
    snap.primary_volume.frame_seq             = 77ULL;
    snap.primary_volume.modality              = SensorModality::OCT_VOLUMETRIC;
    snap.primary_volume.dtype_code            = static_cast<uint8_t>(SensorDType::FLOAT32);
    snap.primary_volume.dims[0]               = 64U;
    snap.primary_volume.dims[1]               = 64U;
    snap.primary_volume.dims[2]               = 1U;
    snap.primary_volume.dims[3]               = 1U;
    snap.primary_volume.voxel_um[0]           = 39.0f;
    snap.primary_volume.voxel_um[1]           = 39.0f;
    snap.primary_volume.voxel_um[2]           = 15.0f;
    snap.primary_volume.zero_copy_data_ptr    = slice_vox.data();
    snap.primary_volume.data_bytes            = slice_vox.size() * sizeof(float);

    TelemetryImageSlicePacket tx_img{};
    assert(ITelemetrySink::extract_central_slice_from_snapshot(snap, tx_img));
    assert(sink->publish_image_slice(tx_img));

    assert(wait_until([&] { return rx_client.poll_next_frame(rx_hdr); }));
    assert(rx_hdr.modality == SensorModality::OCT_VOLUMETRIC);
    assert(rx_hdr.dims[0] == 64U && rx_hdr.dims[1] == 64U && rx_hdr.dims[2] == 1U);
    assert(rx_hdr.data_bytes == 64U * 64U * sizeof(float));
    assert(rx_hdr.zero_copy_data_ptr != nullptr);
    const auto* rx_floats = static_cast<const float*>(rx_hdr.zero_copy_data_ptr);
    assert(std::fabs(rx_floats[0] - 0.0f) < 1.0e-5f);
    assert(std::fabs(rx_floats[123] - 123.0f * 0.25f) < 1.0e-5f);
    assert(sink->frames_sent() >= 3ULL);
    assert(sink->dropped_tx_packets() == 0ULL);

    rx_client.stop();
    sink->stop();
}

void test_spawned_rx_thread_mode() {
    std::cout << "[6/6] Testing spawn_rx_thread=true async client mode...\n";

    SimulatedOpenIgtLinkPeerConfig pcfg{};
    pcfg.auto_stream    = true;
    pcfg.stream_rate_hz = 200U;
    SimulatedOpenIgtLinkPeer peer(pcfg);
    assert(peer.start());

    OpenIgtLinkClientConfig ccfg{};
    ccfg.server_host     = "127.0.0.1";
    ccfg.server_port     = peer.bound_port();
    ccfg.modality        = SensorModality::OPTICAL_TRACKER_6D;
    ccfg.spawn_rx_thread = true;
    OpenIgtLinkClientDriver client(ccfg);
    assert(client.start());

    SensorFrameHeader hdr{};
    assert(wait_until([&] { return client.poll_next_frame(hdr); }));
    assert(client.frames_received() >= 1ULL);

    client.stop();
    peer.stop();
}

} // namespace

int main() {
    test_codec_primitives();
    test_nominal_transform_tdata_image_status();
    test_split_tcp_and_fault_fuzzing();
    test_multiplexer_staleness_watchdog();
    test_server_sink_streaming();
    test_spawned_rx_thread_mode();
    std::cout << "ALL OpenIGTLink v2/v3 Adapter Tests PASSED!\n";
    return 0;
}
