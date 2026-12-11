#pragma once

#include "lockfree_ring_buffer.hpp"
#include "sensor_driver_interface.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace SurgicalCore::HAL {

using VerasonicsHandle = void*;

extern "C" {
struct VerasonicsVolumeMetadataC {
    uint64_t frame_seq;
    uint64_t hw_timestamp_ns;
    uint32_t dim_x;
    uint32_t dim_y;
    uint32_t dim_z;
    uint32_t channels;
    uint8_t  dtype_code;          // SensorDType: 0=FLOAT32, 1=UINT16, 2=UINT8, 3=FLOAT16
    uint8_t  ecg_rwave_in_window; // 1 = safe R-wave trigger window, 0 = veto
    uint16_t reserved;
    float    voxel_um[3];         // Voxel spacing in microns {dx, dy, dz}
    float    confidence;          // Acoustic quality / SNR [0.0 .. 1.0]
    float    T_sensor_to_world[16];
    float    pose_delta_um[3];
};
}

/**
 * @brief C-ABI function-pointer table wrapping Verasonics Vantage C-SDK.
 *
 * Populate directly for C-table injection or leave null to load via dlopen()
 * using symbol names vsnx_openSession, vsnx_closeSession, vsnx_startSequence,
 * vsnx_stopSequence, and vsnx_acquireVolume.
 */
struct VerasonicsVantageApi {
    VerasonicsHandle (*openSession)(const char* device_uri, int* out_err){nullptr};
    void             (*closeSession)(VerasonicsHandle handle){nullptr};
    int              (*startSequence)(VerasonicsHandle handle, int continuous){nullptr};
    int              (*stopSequence)(VerasonicsHandle handle){nullptr};
    /// Returns 1 when a new volume is written, 0 when no frame ready, <0 on error.
    int              (*acquireVolume)(
        VerasonicsHandle handle,
        void* out_buf,
        size_t max_bytes,
        VerasonicsVolumeMetadataC* out_meta){nullptr};

    [[nodiscard]] bool is_complete() const noexcept {
        return openSession && closeSession && startSequence && stopSequence && acquireVolume;
    }
};

enum class VerasonicsTransportBackend : uint8_t {
    C_SDK_DLOPEN      = 0,
    POSIX_SHM_VANTAGE = 1
};

struct alignas(64) VantageShmSlotDescriptor {
    std::atomic<uint64_t> commit_version; // Odd while writing, Even when committed (seqlock)
    uint64_t              frame_seq;
    uint64_t              hw_timestamp_ns;
    uint32_t              dim_x;
    uint32_t              dim_y;
    uint32_t              dim_z;
    uint32_t              channels;
    uint32_t              payload_bytes;
    uint8_t               modality_code;
    uint8_t               dtype_code;
    uint8_t               ecg_rwave_in_window;
    uint8_t               reserved;
    float                 voxel_um[3];
    float                 T_sensor_to_world[16];
    float                 pose_delta_um[3];
    float                 confidence;
};

struct alignas(64) VantageShmControlHeader {
    char                     magic[8]; // "VSNXSHM1"
    uint32_t                 slot_count;
    uint32_t                 slot_capacity_bytes;
    uint64_t                 payload_region_offset;
    std::atomic<uint64_t>    published_frame_seq;
    std::atomic<uint32_t>    published_slot_index;
    VantageShmSlotDescriptor slots[8];
};

struct VerasonicsUsConfig {
    VerasonicsTransportBackend backend{VerasonicsTransportBackend::C_SDK_DLOPEN};
    std::string                sdk_library_path{};
    std::string                device_uri{"vantage://0"};
    VerasonicsVantageApi       injected_api{};

    // POSIX SHM ("VSNXSHM1") settings; shm_name must be <= 30 chars starting with '/' (macOS XNU)
    std::string                shm_name{"/sc_vsnx_0"};
    uint32_t                   shm_ring_slots{4}; // 1 .. 8
    size_t                     shm_slot_bytes{0}; // 0 -> auto from max dims
    bool                       create_shm_if_missing{true};
    bool                       unlink_shm_on_stop{false};

    SensorDType                expected_dtype{SensorDType::FLOAT32};
    uint32_t                   max_dim_x{64};
    uint32_t                   max_dim_y{64};
    uint32_t                   max_dim_z{64};
    uint32_t                   max_channels{1};
    size_t                     max_slab_bytes{0}; // 0 -> auto from max dims
    uint32_t                   nominal_rate_hz{60};
    std::array<float, 3>       default_voxel_um{250.0f, 250.0f, 250.0f};
    bool                       spawn_rx_thread{false};
};

/**
 * @brief Verasonics Vantage 3D Ultrasound / Photoacoustic HAL driver (SensorModality::ULTRASOUND_3D_PA).
 *
 * Supports both C_SDK_DLOPEN (VerasonicsVantageApi via dlopen or C-table injection with 8
 * pre-allocated volumetric slabs + LockFreeRingBuffer) and zero-copy POSIX_SHM_VANTAGE
 * (shm_open + mmap seqlock ring with magic "VSNXSHM1").
 */
class VerasonicsUsDriver final : public ISensorDriver {
public:
    static constexpr size_t      kSlabPoolSize          = 8;
    static constexpr size_t      kCompletedRingCapacity = 8;
    static constexpr size_t      kMaxPosixShmNameLen    = 30;
    static constexpr const char* kVantageShmMagic       = "VSNXSHM1";

    static constexpr const char* kSymOpenSession   = "vsnx_openSession";
    static constexpr const char* kSymCloseSession  = "vsnx_closeSession";
    static constexpr const char* kSymStartSequence = "vsnx_startSequence";
    static constexpr const char* kSymStopSequence  = "vsnx_stopSequence";
    static constexpr const char* kSymAcquireVolume = "vsnx_acquireVolume";

    explicit VerasonicsUsDriver(VerasonicsUsConfig cfg = {});
    ~VerasonicsUsDriver() override;

    VerasonicsUsDriver(const VerasonicsUsDriver&) = delete;
    VerasonicsUsDriver& operator=(const VerasonicsUsDriver&) = delete;

    [[nodiscard]] std::string driver_name() const override {
        return (cfg_.backend == VerasonicsTransportBackend::POSIX_SHM_VANTAGE)
                   ? "Verasonics_Vantage_POSIX_SHM_Driver"
                   : "Verasonics_Vantage_CSDK_Driver";
    }
    [[nodiscard]] SensorModality modality() const noexcept override {
        return SensorModality::ULTRASOUND_3D_PA;
    }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override {
        return cfg_.nominal_rate_hz;
    }
    [[nodiscard]] bool is_volumetric() const noexcept override { return true; }

    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override {
        return running_.load(std::memory_order_acquire);
    }

    bool poll_next_frame(SensorFrameHeader& out_frame) override;

    /// Zero-copy producer helper: attaches to POSIX shm_name and publishes a 3D volume
    /// into the "VSNXSHM1" seqlock ring.
    static bool publish_vantage_shm_volume(
        const std::string& shm_name,
        uint64_t frame_seq,
        uint64_t hw_timestamp_ns,
        uint32_t dim_x,
        uint32_t dim_y,
        uint32_t dim_z,
        uint32_t channels,
        SensorDType dtype,
        const void* voxel_data,
        size_t voxel_bytes,
        float confidence = 0.99f,
        const float* voxel_um_3 = nullptr,
        const float* T_sensor_to_world_16 = nullptr,
        const float* pose_delta_um_3 = nullptr,
        bool ecg_rwave_in_window = true);

    [[nodiscard]] uint64_t frames_ingested() const noexcept {
        return frames_ingested_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t rejected_frames() const noexcept {
        return rejected_frames_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t torn_read_count() const noexcept {
        return torn_reads_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] size_t slab_capacity_bytes() const noexcept {
        return slab_capacity_bytes_;
    }
    [[nodiscard]] size_t mapped_shm_bytes() const noexcept {
        return shm_total_bytes_;
    }
    [[nodiscard]] std::string last_error() const {
        return std::string(last_error_.data());
    }

private:
    bool load_sdk_symbols();
    void unload_sdk();
    bool start_c_sdk();
    void stop_c_sdk();
    bool acquire_c_sdk_into_ring() noexcept;

    bool start_posix_shm();
    void stop_posix_shm();
    bool poll_posix_shm_into_ring() noexcept;

    void rx_thread_loop();

    VerasonicsUsConfig cfg_;
    VerasonicsVantageApi api_{};
    void* dl_handle_{nullptr};
    VerasonicsHandle sdk_handle_{nullptr};
    bool using_injected_api_{false};

    int shm_fd_{-1};
    void* shm_base_{nullptr};
    size_t shm_total_bytes_{0};
    uint64_t last_consumed_seq_{0};

    std::atomic<bool> running_{false};
    std::thread rx_thread_;

    size_t slab_capacity_bytes_{0};
    std::array<std::vector<uint8_t>, kSlabPoolSize> slabs_{};
    uint32_t slab_cursor_{0};
    LockFreeRingBuffer<SensorFrameHeader, kCompletedRingCapacity> completed_ring_{};

    std::atomic<uint64_t> frames_ingested_{0};
    std::atomic<uint64_t> rejected_frames_{0};
    std::atomic<uint64_t> torn_reads_{0};
    std::array<char, 128> last_error_{};
};

[[nodiscard]] std::shared_ptr<VerasonicsUsDriver> create_verasonics_us_from_json(
    const std::string& json_config);

} // namespace SurgicalCore::HAL
