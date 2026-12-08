#pragma once

#include "lockfree_ring_buffer.hpp"
#include "sensor_driver_interface.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

namespace SurgicalCore::HAL {

// ============================================================================
// 1. 10GbE SFP+ UDP Volumetric Sensor Driver (OCT & 3D RF Ultrasound)
// ============================================================================

#pragma pack(push, 1)
struct Udp10GbePacketHeader {
    char     magic[4];            // Must be {'S', 'C', '1', '0'} ("SC10")
    uint64_t frame_seq;           // Monotonic 64-bit volume/frame sequence ID
    uint64_t hw_timestamp_ns;     // Hardware PTP/FPGA timestamp (0 -> use kernel rx timestamp)
    uint16_t frag_idx;            // Fragment index [0 .. total_frags - 1]
    uint16_t total_frags;         // Total UDP fragments in frame (1 .. 4096)
    uint32_t frag_offset_bytes;   // Byte offset of fragment in reassembled volume
    uint32_t frag_payload_bytes;  // Payload bytes following this header in datagram
    uint32_t total_frame_bytes;   // Total expected reassembled volume size in bytes
    uint8_t  modality_code;       // SensorModality (0=OCT_VOLUMETRIC, 1=ULTRASOUND_3D_PA)
    uint8_t  dtype_code;          // SensorDType
    uint16_t flags;               // Bit 0: ecg_rwave_in_window
    uint32_t dims[4];             // Volume dimensions [X, Y, Z, C]
    float    voxel_um[3];         // Voxel pitch in microns
    float    confidence;          // Hardware SNR / tracking confidence [0.0 .. 1.0]
};
#pragma pack(pop)

static_assert(sizeof(Udp10GbePacketHeader) == 72, "Udp10GbePacketHeader wire size must be 72 bytes");

struct alignas(64) SensorFramePacket {
    SensorFrameHeader header{};
    uint64_t          kernel_rx_timestamp_ns{0};
    uint32_t          slab_index{0};
    uint16_t          reassembled_fragments{0};
};

struct Udp10GbeDriverConfig {
    std::string    bind_ipv4{"127.0.0.1"};
    uint16_t       bind_port{0};             // 0 = ephemeral OS-assigned port (query bound_port())
    SensorModality modality{SensorModality::OCT_VOLUMETRIC};
    uint32_t       nominal_rate_hz{100};
    int            so_rcvbuf_bytes{4 * 1024 * 1024};
    size_t         max_frame_bytes{2 * 1024 * 1024};
    bool           spawn_rx_thread{false};
};

class Udp10GbeSensorDriver final : public ISensorDriver {
public:
    static constexpr size_t   kCompletedRingCapacity = 8;
    static constexpr size_t   kSlabPoolSize          = 8;
    static constexpr size_t   kReassemblySlots       = 4;
    static constexpr uint16_t kMaxFragmentsPerFrame  = 4096;

    explicit Udp10GbeSensorDriver(Udp10GbeDriverConfig cfg = {});
    ~Udp10GbeSensorDriver() override;

    [[nodiscard]] std::string driver_name() const override;
    [[nodiscard]] SensorModality modality() const noexcept override { return cfg_.modality; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override { return cfg_.nominal_rate_hz; }
    [[nodiscard]] bool is_volumetric() const noexcept override { return true; }

    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override {
        return running_.load(std::memory_order_acquire);
    }

    bool poll_next_frame(SensorFrameHeader& out_frame) override;
    bool poll_next_packet(SensorFramePacket& out_packet);

    /// Drains all currently queued UDP datagrams from the non-blocking socket.
    uint32_t drain_socket_nonblocking();

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint64_t packets_received() const noexcept {
        return packets_received_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t frames_reassembled() const noexcept {
        return frames_reassembled_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t invalid_or_dropped_packets() const noexcept {
        return dropped_packets_.load(std::memory_order_relaxed);
    }

private:
    struct ReassemblyContext {
        bool                      active{false};
        uint64_t                  frame_seq{0};
        uint64_t                  latest_rx_ns{0};
        uint64_t                  hw_timestamp_ns{0};
        uint16_t                  total_frags{0};
        uint16_t                  received_frags{0};
        uint32_t                  total_frame_bytes{0};
        uint32_t                  accumulated_bytes{0};
        uint32_t                  slab_idx{0};
        Udp10GbePacketHeader      first_hdr{};
        std::array<uint64_t, 64>  frag_bitmap{}; // 4096 fragment bits
    };

    void rx_thread_loop();
    void process_datagram(const uint8_t* buf, size_t len, uint64_t kernel_rx_ns);

    Udp10GbeDriverConfig cfg_;
    int sock_fd_{-1};
    std::atomic<bool> running_{false};
    std::atomic<uint16_t> bound_port_{0};
    std::thread rx_thread_;

    std::array<std::vector<uint8_t>, kSlabPoolSize> payload_slabs_{};
    uint32_t next_slab_cursor_{0};
    std::array<ReassemblyContext, kReassemblySlots> reassembly_{};
    std::vector<uint8_t> rx_scratch_;

    LockFreeRingBuffer<SensorFramePacket, kCompletedRingCapacity> completed_ring_{};

    std::atomic<uint64_t> packets_received_{0};
    std::atomic<uint64_t> frames_reassembled_{0};
    std::atomic<uint64_t> dropped_packets_{0};
};

// ============================================================================
// 2. GMSL2 4K Surgical Endoscope & NIR Fluorescence Driver (POSIX SHM + Linux V4L2)
// ============================================================================

enum class GmslTransportBackend : uint8_t {
    POSIX_SHM_ZERO_COPY = 0,
    LINUX_V4L2_MMAP     = 1
};

struct alignas(64) GmslShmSlotDescriptor {
    std::atomic<uint64_t> commit_version; // Odd while writing, Even (frame_seq*2 + 2) when committed
    uint64_t              frame_seq;
    uint64_t              hw_timestamp_ns;
    uint32_t              width;
    uint32_t              height;
    uint32_t              channels;
    uint32_t              payload_bytes;
    uint8_t               modality_code;
    uint8_t               dtype_code;
    uint16_t              reserved;
    float                 pixel_pitch_um[3];
    float                 T_cam_to_world[16];
    float                 pose_delta_um[3];
    float                 confidence;
};

struct alignas(64) GmslShmControlHeader {
    char                  magic[8]; // "SCGMSL02"
    uint32_t              slot_count;
    uint32_t              slot_capacity_bytes;
    uint64_t              payload_region_offset;
    std::atomic<uint64_t> published_frame_seq;
    std::atomic<uint32_t> published_slot_index;
    GmslShmSlotDescriptor slots[8];
};

struct GmslCameraDriverConfig {
    GmslTransportBackend backend{GmslTransportBackend::POSIX_SHM_ZERO_COPY};
    // Note: Keep POSIX shm_name <= 30 chars starting with '/' for macOS XNU PSHMNAMLEN compatibility
    std::string          shm_name{"/sc_gmsl_0"};
    std::string          v4l2_device_path{"/dev/video0"};
    SensorModality       modality{SensorModality::STEREO_RGBD_CV};
    uint32_t             nominal_rate_hz{60};
    uint32_t             width{3840};          // 4K UHD default
    uint32_t             height{2160};
    uint32_t             channels{4};          // RGBA / RGB+NIR
    uint32_t             shm_ring_slots{4};    // 1 .. 8
    size_t               shm_slot_bytes{0};    // 0 -> auto (width * height * channels)
    bool                 create_shm_if_missing{true};
    bool                 unlink_shm_on_stop{false};
};

class ShmOrV4l2GmslCameraDriver final : public ISensorDriver {
public:
    explicit ShmOrV4l2GmslCameraDriver(GmslCameraDriverConfig cfg = {});
    ~ShmOrV4l2GmslCameraDriver() override;

    [[nodiscard]] std::string driver_name() const override;
    [[nodiscard]] SensorModality modality() const noexcept override { return cfg_.modality; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override { return cfg_.nominal_rate_hz; }
    [[nodiscard]] bool is_volumetric() const noexcept override { return true; }

    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override {
        return running_.load(std::memory_order_acquire);
    }

    bool poll_next_frame(SensorFrameHeader& out_frame) override;

    /// Zero-copy producer helper: opens/attaches to POSIX shm_name in an independent mmap
    /// and publishes a 4K/NIR frame into the shared-memory ring (works across processes/threads).
    static bool publish_frame_to_posix_shm(
        const std::string& shm_name,
        uint64_t frame_seq,
        uint64_t hw_timestamp_ns,
        uint32_t width,
        uint32_t height,
        uint32_t channels,
        SensorModality modality,
        SensorDType dtype,
        const void* pixel_data,
        size_t pixel_bytes,
        float confidence = 0.99f,
        const float* T_cam_to_world_16 = nullptr,
        const float* pose_delta_um_3 = nullptr);

    [[nodiscard]] uint64_t frames_ingested() const noexcept {
        return frames_ingested_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] size_t mapped_shm_bytes() const noexcept { return shm_total_bytes_; }

private:
    bool start_posix_shm();
    void stop_posix_shm();
    bool poll_posix_shm(SensorFrameHeader& out_frame);

    bool start_linux_v4l2();
    void stop_linux_v4l2();
    bool poll_linux_v4l2(SensorFrameHeader& out_frame);

    GmslCameraDriverConfig cfg_;
    std::atomic<bool> running_{false};

    // POSIX shm_open + mmap state
    int shm_fd_{-1};
    void* shm_base_{nullptr};
    size_t shm_total_bytes_{0};
    uint64_t last_consumed_seq_{0};

    // Linux V4L2 mmap buffer state
    int v4l2_fd_{-1};
#ifdef __linux__
    struct V4l2MappedBuffer {
        void*  ptr{nullptr};
        size_t length{0};
    };
    std::vector<V4l2MappedBuffer> v4l2_buffers_{};
    int v4l2_held_buf_idx_{-1};
    uint64_t v4l2_frame_seq_{0};
#endif

    std::atomic<uint64_t> frames_ingested_{0};
};

// ============================================================================
// 3. Low-Latency UDP 6-DoF SE(3) Tracker, 6-Axis Force/Torque & ECG Driver
// ============================================================================

#pragma pack(push, 1)
struct UdpTrackerForceBioPacket {
    char     magic[4];               // Must be {'S', 'C', 'T', 'B'} ("SCTB")
    uint64_t frame_seq;
    uint64_t hw_timestamp_ns;        // 0 -> stamp kernel/monotonic rx timestamp
    uint8_t  modality_code;          // OPTICAL_TRACKER_6D (4) or FORCE_BIO_TELEMETRY (5)
    uint8_t  ecg_rwave_in_window;    // 1 = safe R-wave trigger window, 0 = veto
    uint16_t valid_mask;             // Bit 0: Pose SE(3), Bit 1: 6D Wrench, Bit 2: ECG
    float    T_sensor_to_world[16];  // 4x4 homogeneous SE(3) rigid transform
    float    pose_delta_um[3];       // Differential tracking displacement [dx, dy, dz] (um)
    float    wrench_6d[6];           // [Fx, Fy, Fz (N), Tx, Ty, Tz (N*m)]
    float    confidence;             // Optical fiducial / sensor quality [0.0 .. 1.0]
};
#pragma pack(pop)

static_assert(sizeof(UdpTrackerForceBioPacket) == 128,
              "UdpTrackerForceBioPacket wire size must be 128 bytes");

struct UdpTrackerForceBioConfig {
    std::string    bind_ipv4{"127.0.0.1"};
    uint16_t       bind_port{0};     // 0 = ephemeral OS-assigned port
    SensorModality modality{SensorModality::FORCE_BIO_TELEMETRY};
    uint32_t       nominal_rate_hz{1000};
    int            so_rcvbuf_bytes{512 * 1024};
};

class UdpTrackerForceBioDriver final : public ISensorDriver {
public:
    static constexpr size_t kTelemetryRingCapacity = 32;

    explicit UdpTrackerForceBioDriver(UdpTrackerForceBioConfig cfg = {});
    ~UdpTrackerForceBioDriver() override;

    [[nodiscard]] std::string driver_name() const override;
    [[nodiscard]] SensorModality modality() const noexcept override { return cfg_.modality; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override { return cfg_.nominal_rate_hz; }
    [[nodiscard]] bool is_volumetric() const noexcept override { return false; }

    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override {
        return running_.load(std::memory_order_acquire);
    }

    bool poll_next_frame(SensorFrameHeader& out_frame) override;
    uint32_t drain_socket_nonblocking();

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint64_t packets_received() const noexcept {
        return packets_received_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] std::array<float, 6> latest_wrench_6d() const noexcept;

private:
    UdpTrackerForceBioConfig cfg_;
    int sock_fd_{-1};
    std::atomic<bool> running_{false};
    std::atomic<uint16_t> bound_port_{0};

    LockFreeRingBuffer<SensorFrameHeader, kTelemetryRingCapacity> telemetry_ring_{};
    std::array<std::atomic<float>, 6> latest_wrench_{};
    std::atomic<uint64_t> packets_received_{0};
};

} // namespace SurgicalCore::HAL
