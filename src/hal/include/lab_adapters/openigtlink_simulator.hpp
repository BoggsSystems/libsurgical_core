#pragma once

#include "lab_adapters/openigtlink_driver.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace SurgicalCore::HAL {

struct SimulatedOpenIgtLinkPeerConfig {
    std::string bind_ipv4{"127.0.0.1"};
    uint16_t    bind_port{0}; // 0 = ephemeral OS-assigned port (query bound_port())
    std::string device_name{"NDI_Polaris_0"};
    uint16_t    protocol_version{IgtlCodec::kVersionV1V2};
    bool        auto_stream{false};
    uint32_t    stream_rate_hz{100};
    bool        stream_volumetric_image{false};
    uint16_t    image_dims[3]{16, 16, 4};
};

/**
 * @brief Reusable 127.0.0.1 TCP NDI/PLUS OpenIGTLink v2/v3 Simulator Peer.
 *
 * Accepts TCP client connections on loopback and supports both deterministic
 * message injection (TRANSFORM, TDATA, IMAGE, STATUS, raw/split/corrupt frames)
 * and autonomous periodic streaming with pause/stall injection.
 */
class SimulatedOpenIgtLinkPeer {
public:
    explicit SimulatedOpenIgtLinkPeer(SimulatedOpenIgtLinkPeerConfig cfg = {});
    ~SimulatedOpenIgtLinkPeer();

    SimulatedOpenIgtLinkPeer(const SimulatedOpenIgtLinkPeer&) = delete;
    SimulatedOpenIgtLinkPeer& operator=(const SimulatedOpenIgtLinkPeer&) = delete;

    bool start();
    void stop();
    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool has_client() const noexcept {
        return client_connected_.load(std::memory_order_acquire);
    }
    bool wait_for_client(uint32_t timeout_ms = 1000);

    // Deterministic packet injection API
    bool send_transform(
        const std::string& device_name,
        const std::array<float, 16>& T_row_major,
        uint64_t timestamp_ns = 0,
        uint16_t protocol_version = 0);

    bool send_tdata(
        const std::string& device_name,
        const std::vector<std::array<float, 16>>& tool_transforms,
        uint64_t timestamp_ns = 0,
        uint16_t protocol_version = 0);

    bool send_image(
        const std::string& device_name,
        uint16_t width,
        uint16_t height,
        uint16_t depth,
        uint8_t num_components,
        SensorDType dtype,
        const std::array<float, 3>& spacing_mm,
        const std::array<float, 16>& T_row_major,
        const void* voxel_data,
        size_t voxel_bytes,
        uint64_t timestamp_ns = 0,
        uint8_t endian = static_cast<uint8_t>(IgtlCodec::ImageEndian::BIG),
        uint16_t protocol_version = 0);

    bool send_status(
        const std::string& device_name,
        uint16_t code,
        uint64_t sub_code,
        const std::string& error_name,
        const std::string& status_text,
        uint64_t timestamp_ns = 0,
        uint16_t protocol_version = 0);

    /// Sends arbitrary raw bytes to the connected client (for adversarial/corrupt/oversized testing).
    bool send_raw_bytes(const void* data, size_t len);

    /// Sends an OpenIGTLink packet split into multiple TCP segments to test partial reads.
    bool send_split_packet(
        const std::vector<uint8_t>& packet,
        size_t chunk_size,
        uint32_t inter_chunk_delay_us = 100);

    // Autonomous streaming controls
    void set_stream_paused(bool paused) noexcept {
        stream_paused_.store(paused, std::memory_order_release);
    }
    void set_pose_offset_mm(float dx, float dy, float dz) noexcept {
        pose_offset_mm_[0].store(dx, std::memory_order_release);
        pose_offset_mm_[1].store(dy, std::memory_order_release);
        pose_offset_mm_[2].store(dz, std::memory_order_release);
    }

    [[nodiscard]] uint64_t packets_sent() const noexcept {
        return packets_sent_.load(std::memory_order_relaxed);
    }

private:
    void peer_thread_loop();
    bool send_all_locked(const uint8_t* data, size_t len);
    bool wrap_and_send(
        uint16_t version,
        std::string_view device_type,
        std::string_view device_name,
        uint64_t timestamp_ns,
        const uint8_t* content,
        size_t content_len);

    SimulatedOpenIgtLinkPeerConfig cfg_;
    int listen_fd_{-1};
    int client_fd_{-1};
    std::atomic<bool> running_{false};
    std::atomic<bool> client_connected_{false};
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<bool> stream_paused_{false};
    std::array<std::atomic<float>, 3> pose_offset_mm_{};
    std::atomic<uint64_t> packets_sent_{0};

    std::mutex tx_mutex_;
    std::thread peer_thread_;
};

} // namespace SurgicalCore::HAL
