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

using ThorlabsDevHandle = void*;

extern "C" {
struct ThorlabsVolumeMetadataC {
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
    float    confidence;          // SNR / quality [0.0 .. 1.0]
    float    T_sensor_to_world[16];
    float    pose_delta_um[3];
};
}

/**
 * @brief C-ABI function-pointer table wrapping Thorlabs SpectralRadar C-API.
 *
 * Populate directly for C-table injection or leave null to load via dlopen()
 * using symbol names sr_initDevice, sr_closeDevice, sr_startMeasurement,
 * sr_stopMeasurement, and sr_acquireVolume.
 */
struct ThorlabsSpectralRadarApi {
    ThorlabsDevHandle (*initDevice)(const char* device_uri, int* out_err){nullptr};
    void              (*closeDevice)(ThorlabsDevHandle dev){nullptr};
    int               (*startMeasurement)(ThorlabsDevHandle dev, int continuous){nullptr};
    int               (*stopMeasurement)(ThorlabsDevHandle dev){nullptr};
    /// Returns 1 when a new volume is written, 0 when no frame ready, <0 on error.
    int               (*acquireVolume)(
        ThorlabsDevHandle dev,
        void* out_buf,
        size_t max_bytes,
        ThorlabsVolumeMetadataC* out_meta){nullptr};

    [[nodiscard]] bool is_complete() const noexcept {
        return initDevice && closeDevice && startMeasurement && stopMeasurement && acquireVolume;
    }
};

struct ThorlabsOctConfig {
    std::string              sdk_library_path{};
    std::string              device_uri{"spectralradar://0"};
    ThorlabsSpectralRadarApi injected_api{};
    SensorDType              expected_dtype{SensorDType::FLOAT32};
    uint32_t                 max_dim_x{64};
    uint32_t                 max_dim_y{64};
    uint32_t                 max_dim_z{64};
    uint32_t                 max_channels{1};
    size_t                   max_slab_bytes{0}; // 0 -> auto from max_dim_* * elem_size
    uint32_t                 nominal_rate_hz{100};
    std::array<float, 3>     default_voxel_um{39.0f, 39.0f, 15.0f};
    bool                     spawn_rx_thread{false};
};

/**
 * @brief Thorlabs SpectralRadar OCT HAL driver (SensorModality::OCT_VOLUMETRIC).
 *
 * Pre-allocates 8 volumetric slabs + LockFreeRingBuffer in start() with zero heap
 * allocations on poll_next_frame(). Supports both 64x64x64 FLOAT32 volumes for the
 * 3D ONNX pipeline and UINT16 raw spectral fringe volumes.
 */
class ThorlabsOctDriver final : public ISensorDriver {
public:
    static constexpr size_t kSlabPoolSize          = 8;
    static constexpr size_t kCompletedRingCapacity = 8;

    static constexpr const char* kSymInitDevice       = "sr_initDevice";
    static constexpr const char* kSymCloseDevice      = "sr_closeDevice";
    static constexpr const char* kSymStartMeasurement = "sr_startMeasurement";
    static constexpr const char* kSymStopMeasurement  = "sr_stopMeasurement";
    static constexpr const char* kSymAcquireVolume    = "sr_acquireVolume";

    explicit ThorlabsOctDriver(ThorlabsOctConfig cfg = {});
    ~ThorlabsOctDriver() override;

    ThorlabsOctDriver(const ThorlabsOctDriver&) = delete;
    ThorlabsOctDriver& operator=(const ThorlabsOctDriver&) = delete;

    [[nodiscard]] std::string driver_name() const override {
        return "Thorlabs_SpectralRadar_OCT_Driver";
    }
    [[nodiscard]] SensorModality modality() const noexcept override {
        return SensorModality::OCT_VOLUMETRIC;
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

    [[nodiscard]] uint64_t frames_ingested() const noexcept {
        return frames_ingested_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t rejected_frames() const noexcept {
        return rejected_frames_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] size_t slab_capacity_bytes() const noexcept {
        return slab_capacity_bytes_;
    }
    [[nodiscard]] std::string last_error() const {
        return std::string(last_error_.data());
    }

private:
    bool load_sdk_symbols();
    void unload_sdk();
    bool acquire_one_into_ring() noexcept;
    void rx_thread_loop();

    ThorlabsOctConfig cfg_;
    ThorlabsSpectralRadarApi api_{};
    void* dl_handle_{nullptr};
    ThorlabsDevHandle dev_handle_{nullptr};
    bool using_injected_api_{false};

    std::atomic<bool> running_{false};
    std::thread rx_thread_;

    size_t slab_capacity_bytes_{0};
    std::array<std::vector<uint8_t>, kSlabPoolSize> slabs_{};
    uint32_t slab_cursor_{0};
    LockFreeRingBuffer<SensorFrameHeader, kCompletedRingCapacity> completed_ring_{};

    std::atomic<uint64_t> frames_ingested_{0};
    std::atomic<uint64_t> rejected_frames_{0};
    std::array<char, 128> last_error_{};
};

[[nodiscard]] std::shared_ptr<ThorlabsOctDriver> create_thorlabs_oct_from_json(
    const std::string& json_config);

} // namespace SurgicalCore::HAL
