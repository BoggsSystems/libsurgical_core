#pragma once

#include "hal_driver_registry.hpp"
#include "lockfree_ring_buffer.hpp"
#include "sensor_driver_interface.hpp"
#include "telemetry_sink_interface.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace SurgicalCore::HAL {

// ============================================================================
// 1. OpenIGTLink v2/v3 Binary Wire Codec (Pure C++23, Zero-Allocation)
// ============================================================================

namespace IgtlCodec {

inline constexpr size_t   kHeaderSize             = 58U;
inline constexpr size_t   kExtendedHeaderSize     = 12U;
inline constexpr size_t   kTransformBodySize      = 48U;
inline constexpr size_t   kTDataElementSize48     = 48U;
inline constexpr size_t   kTDataElementSize70     = 70U;
inline constexpr size_t   kImageHeaderSize        = 72U;
inline constexpr size_t   kStatusHeaderSize       = 30U;
inline constexpr uint16_t kVersionV1V2            = 1U;
inline constexpr uint16_t kVersionV3              = 2U;
inline constexpr uint64_t kEcma182Poly            = 0x42F0E1EBA9EA3693ULL;
inline constexpr size_t   kMaxTDataTools          = 16U;
inline constexpr size_t   kMaxStatusTextBytes     = 128U;

enum class ImageScalarType : uint8_t {
    INT8    = 2,
    UINT8   = 3,
    INT16   = 4,
    UINT16  = 5,
    INT32   = 6,
    UINT32  = 7,
    FLOAT32 = 10,
    FLOAT64 = 11
};

enum class ImageEndian : uint8_t {
    BIG    = 1,
    LITTLE = 2
};

enum class ImageCoordinate : uint8_t {
    RAS = 1,
    LPS = 2
};

enum class StatusCode : uint16_t {
    STATUS_INVALID             = 0,
    STATUS_OK                  = 1,
    STATUS_UNKNOWN_ERROR       = 2,
    STATUS_PANIC_MODE          = 3,
    STATUS_NOT_FOUND           = 4,
    STATUS_ACCESS_DENIED       = 5,
    STATUS_BUSY                = 6,
    STATUS_TIME_OUT            = 7,
    STATUS_OVERFLOW            = 8,
    STATUS_CHECKSUM_ERROR      = 9,
    STATUS_CONFIG_ERROR        = 10,
    STATUS_RESOURCE_ERROR      = 11,
    STATUS_UNKNOWN_INSTRUCTION = 12,
    STATUS_NOT_READY           = 13,
    STATUS_MANUAL_MODE         = 14,
    STATUS_DISABLED            = 15,
    STATUS_NOT_PRESENT         = 16,
    STATUS_UNKNOWN_VERSION     = 17,
    STATUS_HARDWARE_FAILURE    = 18,
    STATUS_SHUT_DOWN           = 19
};

struct IgtlHeader {
    uint16_t             version{kVersionV1V2};
    std::array<char, 13> device_type{};
    std::array<char, 21> device_name{};
    uint64_t             timestamp_raw{0};   // 32.32 fixed-point
    uint64_t             body_size{0};
    uint64_t             crc{0};
};

struct IgtlExtendedHeader {
    uint16_t ext_header_size{kExtendedHeaderSize};
    uint16_t metadata_header_size{0};
    uint32_t metadata_size{0};
    uint32_t msg_id{0};
};

struct IgtlTransform {
    std::array<char, 21>  tool_name{};
    uint8_t               tool_type{2};      // 6D by default
    std::array<float, 16> matrix_row_major{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    }; // Translation in mm at [3], [7], [11]
};

struct IgtlImageHeader {
    uint16_t              version{1};
    uint8_t               num_components{1};
    uint8_t               scalar_type{static_cast<uint8_t>(ImageScalarType::FLOAT32)};
    uint8_t               endian{static_cast<uint8_t>(ImageEndian::BIG)};
    uint8_t               coordinate{static_cast<uint8_t>(ImageCoordinate::RAS)};
    std::array<uint16_t, 3> size{0, 0, 0};
    std::array<float, 16> matrix_row_major{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    }; // Normalized rotation + translation in mm
    std::array<float, 3>  spacing_mm{1.0f, 1.0f, 1.0f};
    std::array<uint16_t, 3> subvol_offset{0, 0, 0};
    std::array<uint16_t, 3> subvol_size{0, 0, 0};
};

struct IgtlStatus {
    uint16_t                             code{static_cast<uint16_t>(StatusCode::STATUS_OK)};
    uint64_t                             sub_code{0};
    std::array<char, 21>                 error_name{};
    std::array<char, kMaxStatusTextBytes> status_text{};
    uint64_t                             timestamp_ns{0};
};

/// Official ECMA-182 CRC-64 (polynomial 0x42F0E1EBA9EA3693ULL, init 0, no final XOR).
[[nodiscard]] uint64_t ecma182_crc64(const uint8_t* data, size_t len, uint64_t init_crc = 0ULL) noexcept;

/// Converts nanoseconds to OpenIGTLink 32.32 fixed-point timestamp.
[[nodiscard]] uint64_t ns_to_igtl_timestamp(uint64_t ns) noexcept;

/// Converts OpenIGTLink 32.32 fixed-point timestamp to nanoseconds.
[[nodiscard]] uint64_t igtl_timestamp_to_ns(uint64_t igtl_ts) noexcept;

/// Encodes a 58-byte big-endian OpenIGTLink header (computes CRC-64 over body if body != nullptr).
void encode_header(
    uint8_t* out_hdr_58,
    uint16_t version,
    std::string_view device_type,
    std::string_view device_name,
    uint64_t timestamp_raw,
    uint64_t body_size,
    uint64_t crc) noexcept;

/// Decodes a 58-byte big-endian OpenIGTLink header.
[[nodiscard]] bool decode_header(const uint8_t* hdr_58, IgtlHeader& out_hdr) noexcept;

/// Resolves v2 (version==1) or v3 (version==2, 12-byte extended header) content slice inside body.
[[nodiscard]] bool resolve_body_content(
    const IgtlHeader& hdr,
    const uint8_t* body,
    size_t body_len,
    const uint8_t*& out_content,
    size_t& out_content_len,
    IgtlExtendedHeader* out_ext = nullptr) noexcept;

/// Encodes 12 big-endian floats (3x4 col-wise) from row-major 4x4 matrix (translation in mm).
[[nodiscard]] bool encode_transform_body(
    uint8_t* out_48,
    const std::array<float, 16>& T_row_major) noexcept;

/// Decodes 12 big-endian floats (3x4 col-wise) into row-major 4x4 matrix; rejects NaN/Inf.
[[nodiscard]] bool decode_transform_body(
    const uint8_t* content,
    size_t content_len,
    std::array<float, 16>& out_T_row_major) noexcept;

/// Encodes N * 48-byte TDATA elements into out_buf (returns bytes written, or 0 on overflow/NaN).
[[nodiscard]] size_t encode_tdata_body(
    uint8_t* out_buf,
    size_t out_capacity,
    const std::array<float, 16>* transforms,
    size_t count) noexcept;

/// Decodes TDATA (supports 48-byte elements and standard 70-byte igtl_tdata_element); rejects NaN/Inf.
[[nodiscard]] bool decode_tdata_body(
    const uint8_t* content,
    size_t content_len,
    std::array<IgtlTransform, kMaxTDataTools>& out_tools,
    size_t& out_tool_count) noexcept;

/// Encodes 72-byte IMAGE header + voxel payload into out_buf (returns total body bytes, or 0 on error).
[[nodiscard]] size_t encode_image_body(
    uint8_t* out_buf,
    size_t out_capacity,
    const IgtlImageHeader& img_hdr,
    const void* voxel_data,
    size_t voxel_bytes) noexcept;

/// Decodes 72-byte IMAGE header and copies/endian-converts voxel payload into out_slab.
[[nodiscard]] bool decode_image_body(
    const uint8_t* content,
    size_t content_len,
    IgtlImageHeader& out_img_hdr,
    uint8_t* out_slab,
    size_t out_slab_capacity,
    size_t& out_voxel_bytes) noexcept;

/// Encodes 30-byte STATUS header + status string into out_buf (returns total body bytes).
[[nodiscard]] size_t encode_status_body(
    uint8_t* out_buf,
    size_t out_capacity,
    uint16_t code,
    uint64_t sub_code,
    std::string_view error_name,
    std::string_view status_text) noexcept;

/// Decodes 30-byte STATUS header + status string without heap allocations.
[[nodiscard]] bool decode_status_body(
    const uint8_t* content,
    size_t content_len,
    IgtlStatus& out_status) noexcept;

/// Helper: wraps a body buffer with a 58-byte v2 (version=1) or v3 (version=2) header + CRC-64.
[[nodiscard]] size_t finalize_frame(
    uint8_t* frame_buf,
    size_t frame_capacity,
    uint16_t version,
    std::string_view device_type,
    std::string_view device_name,
    uint64_t timestamp_raw,
    size_t body_size) noexcept;

} // namespace IgtlCodec

// ============================================================================
// 2. OpenIgtLinkClientDriver (HAL::ISensorDriver)
// ============================================================================

struct OpenIgtLinkClientConfig {
    std::string    server_host{"127.0.0.1"};
    uint16_t       server_port{18944};
    SensorModality modality{SensorModality::OPTICAL_TRACKER_6D};
    uint32_t       nominal_rate_hz{100};
    size_t         max_image_bytes{2U * 1024U * 1024U};
    size_t         max_body_bytes{2U * 1024U * 1024U + 256U};
    int            so_rcvbuf_bytes{2 * 1024 * 1024};
    uint32_t       connect_timeout_ms{1000};
    bool           spawn_rx_thread{false};
    bool           strict_modality_filter{false};
    std::string    target_device_name{};
    uint32_t       target_tool_index{0};
};

class OpenIgtLinkClientDriver final : public ISensorDriver {
public:
    static constexpr size_t kSlabPoolSize          = 8;
    static constexpr size_t kCompletedRingCapacity = 8;
    static constexpr size_t kStatusRingCapacity    = 16;

    explicit OpenIgtLinkClientDriver(OpenIgtLinkClientConfig cfg = {});
    ~OpenIgtLinkClientDriver() override;

    OpenIgtLinkClientDriver(const OpenIgtLinkClientDriver&) = delete;
    OpenIgtLinkClientDriver& operator=(const OpenIgtLinkClientDriver&) = delete;

    [[nodiscard]] std::string driver_name() const override;
    [[nodiscard]] SensorModality modality() const noexcept override { return cfg_.modality; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override { return cfg_.nominal_rate_hz; }
    [[nodiscard]] bool is_volumetric() const noexcept override {
        return cfg_.modality == SensorModality::ULTRASOUND_3D_PA ||
               cfg_.modality == SensorModality::OCT_VOLUMETRIC;
    }

    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override {
        return running_.load(std::memory_order_acquire);
    }

    /// Zero-allocation hot path: drains non-blocking TCP stream (if !spawn_rx_thread) and pops next frame.
    bool poll_next_frame(SensorFrameHeader& out_frame) override;

    /// Drains all currently queued TCP bytes and parses complete OpenIGTLink packets (zero allocation).
    uint32_t drain_socket_nonblocking();

    /// Pops latest STATUS message received from the peer (zero allocation).
    bool poll_next_status(IgtlCodec::IgtlStatus& out_status) noexcept;

    /// Returns a snapshot of the most recent TDATA multi-tool elements (zero allocation).
    [[nodiscard]] size_t copy_latest_tdata(
        std::array<IgtlCodec::IgtlTransform, IgtlCodec::kMaxTDataTools>& out_tools) const noexcept;

    [[nodiscard]] bool is_peer_connected() const noexcept {
        return peer_connected_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint64_t frames_received() const noexcept {
        return frames_received_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t status_messages_received() const noexcept {
        return status_received_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t dropped_packets() const noexcept {
        return dropped_packets_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t crc_error_drops() const noexcept {
        return crc_error_drops_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t oversized_drops() const noexcept {
        return oversized_drops_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t nan_matrix_drops() const noexcept {
        return nan_matrix_drops_.load(std::memory_order_relaxed);
    }

private:
    enum class RxParseState : uint8_t {
        READING_MESSAGE = 0,
        SKIPPING_OVERSIZED = 1
    };

    void rx_thread_loop();
    void process_rx_buffer();
    void handle_decoded_message(const IgtlCodec::IgtlHeader& hdr, const uint8_t* body, size_t body_len);
    void push_frame_to_ring(const SensorFrameHeader& frame) noexcept;
    void update_pose_delta(SensorFrameHeader& frame) noexcept;

    OpenIgtLinkClientConfig cfg_;
    int sock_fd_{-1};
    std::atomic<bool> running_{false};
    std::atomic<bool> peer_connected_{false};
    std::thread rx_thread_;

    // Pre-allocated in start(): 8-slab volumetric pool + RX stream scratch buffer
    std::array<std::vector<uint8_t>, kSlabPoolSize> payload_slabs_{};
    uint32_t next_slab_cursor_{0};
    std::vector<uint8_t> rx_buf_{};
    size_t rx_len_{0};
    RxParseState parse_state_{RxParseState::READING_MESSAGE};
    uint64_t oversized_remaining_{0};

    // Pose differential tracking (zero-allocation)
    bool has_prev_translation_{false};
    std::array<float, 3> prev_translation_mm_{0.0f, 0.0f, 0.0f};
    uint64_t frame_seq_{0};

    // Lock-free rings and latest multi-tool TDATA snapshot
    LockFreeRingBuffer<SensorFrameHeader, kCompletedRingCapacity> completed_ring_{};
    LockFreeRingBuffer<IgtlCodec::IgtlStatus, kStatusRingCapacity> status_ring_{};

    std::atomic<uint64_t> tdata_seq_{0};
    std::array<IgtlCodec::IgtlTransform, IgtlCodec::kMaxTDataTools> latest_tdata_{};
    size_t latest_tdata_count_{0};

    std::atomic<uint64_t> frames_received_{0};
    std::atomic<uint64_t> status_received_{0};
    std::atomic<uint64_t> dropped_packets_{0};
    std::atomic<uint64_t> crc_error_drops_{0};
    std::atomic<uint64_t> oversized_drops_{0};
    std::atomic<uint64_t> nan_matrix_drops_{0};
};

[[nodiscard]] std::shared_ptr<OpenIgtLinkClientDriver> create_openigtlink_client_from_json(
    const std::string& json_config);

// ============================================================================
// 3. OpenIgtLinkServerSink (HAL::ITelemetrySink)
// ============================================================================

struct OpenIgtLinkServerConfig {
    std::string bind_ipv4{"127.0.0.1"};
    uint16_t    bind_port{0};          // 0 = ephemeral OS-assigned port (query bound_port())
    std::string device_name{"SurgicalCore"};
    uint16_t    protocol_version{IgtlCodec::kVersionV1V2};
    bool        image_big_endian{true};
    size_t      max_clients{8};
};

class OpenIgtLinkServerSink final : public ITelemetrySink {
public:
    static constexpr size_t kMaxClients            = 8;
    static constexpr size_t kTransformRingCapacity = 64;
    static constexpr size_t kStatusRingCapacity    = 32;
    static constexpr size_t kImageRingCapacity     = 16;
    static constexpr size_t kTxScratchBytes        = 65536U;

    explicit OpenIgtLinkServerSink(OpenIgtLinkServerConfig cfg = {});
    ~OpenIgtLinkServerSink() override;

    OpenIgtLinkServerSink(const OpenIgtLinkServerSink&) = delete;
    OpenIgtLinkServerSink& operator=(const OpenIgtLinkServerSink&) = delete;

    [[nodiscard]] std::string sink_name() const override {
        return "OpenIGTLink_TCP_Server_Sink";
    }

    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override {
        return running_.load(std::memory_order_acquire);
    }

    /// Zero-allocation lock-free enqueue on real-time thread.
    bool publish_transform(const TelemetryTransformPacket& pkt) noexcept override;
    bool publish_status(const TelemetryStatusPacket& pkt) noexcept override;
    bool publish_image_slice(const TelemetryImageSlicePacket& pkt) noexcept override;

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] size_t connected_client_count() const noexcept {
        return connected_clients_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint64_t frames_sent() const noexcept {
        return frames_sent_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t dropped_tx_packets() const noexcept {
        return dropped_tx_packets_.load(std::memory_order_relaxed);
    }

private:
    void server_thread_loop();
    void accept_pending_clients();
    void broadcast_tx_buffer(const uint8_t* data, size_t len);
    void close_client_slot(size_t idx);

    OpenIgtLinkServerConfig cfg_;
    int listen_fd_{-1};
    std::atomic<bool> running_{false};
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<size_t> connected_clients_{0};
    std::thread worker_thread_;

    std::array<int, kMaxClients> client_fds_{};
    std::vector<uint8_t> tx_scratch_{};

    LockFreeRingBuffer<TelemetryTransformPacket, kTransformRingCapacity> transform_ring_{};
    LockFreeRingBuffer<TelemetryStatusPacket, kStatusRingCapacity>       status_ring_{};
    LockFreeRingBuffer<TelemetryImageSlicePacket, kImageRingCapacity>    image_ring_{};

    std::atomic<uint64_t> frames_sent_{0};
    std::atomic<uint64_t> dropped_tx_packets_{0};
};

using OpenIGTLinkServerSink = OpenIgtLinkServerSink;

[[nodiscard]] std::shared_ptr<OpenIgtLinkServerSink> create_openigtlink_server_from_json(
    const std::string& json_config);

} // namespace SurgicalCore::HAL

#include "lab_adapters/openigtlink_simulator.hpp"
