#include "lab_adapters/thorlabs_oct_driver.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#if defined(__GNUC__) || defined(__clang__)
#define SC_MOCK_SDK_EXPORT __attribute__((visibility("default")))
#else
#define SC_MOCK_SDK_EXPORT
#endif

namespace {

constexpr uint32_t kDim = 64U;
constexpr size_t   kVoxelCount = static_cast<size_t>(kDim) * kDim * kDim;

struct MockSpectralRadarState {
    bool                 running{false};
    bool                 fringe_u16_mode{false};
    std::atomic<bool>    stalled{false};
    std::atomic<uint64_t> frame_seq{0};
    std::vector<float>   float_volume;
    std::vector<uint16_t> u16_fringe;
};

uint64_t steady_now_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

void populate_synthetic_oct_volume(std::vector<float>& vol) {
    vol.resize(kVoxelCount);
    for (uint32_t z = 0; z < kDim; ++z) {
        float val = 0.04f;
        if (z >= 48U) {
            val = 0.96f; // Critical basal safety floor
        } else if (z >= 12U && z <= 26U) {
            val = 0.88f; // Target pathology band
        } else if (z >= 27U) {
            val = 0.25f; // Deep healthy stroma
        }
        const size_t z_off = static_cast<size_t>(z) * kDim * kDim;
        for (size_t xy = 0; xy < kDim * kDim; ++xy) {
            vol[z_off + xy] = val;
        }
    }
}

void populate_synthetic_fringe_u16(std::vector<uint16_t>& vol) {
    vol.resize(kVoxelCount);
    for (size_t i = 0; i < kVoxelCount; ++i) {
        vol[i] = static_cast<uint16_t>(2048U + ((i * 37U) & 0x0FFFU));
    }
}

} // namespace

extern "C" {

SC_MOCK_SDK_EXPORT SurgicalCore::HAL::ThorlabsDevHandle sr_initDevice(
    const char* device_uri,
    int* out_err)
{
    if (out_err) {
        *out_err = 0;
    }
    auto* st = new MockSpectralRadarState();
    if (device_uri && std::string(device_uri).find("fringe_u16") != std::string::npos) {
        st->fringe_u16_mode = true;
    }
    populate_synthetic_oct_volume(st->float_volume);
    populate_synthetic_fringe_u16(st->u16_fringe);
    return static_cast<SurgicalCore::HAL::ThorlabsDevHandle>(st);
}

SC_MOCK_SDK_EXPORT void sr_closeDevice(SurgicalCore::HAL::ThorlabsDevHandle dev) {
    auto* st = static_cast<MockSpectralRadarState*>(dev);
    delete st;
}

SC_MOCK_SDK_EXPORT int sr_startMeasurement(
    SurgicalCore::HAL::ThorlabsDevHandle dev,
    int continuous)
{
    (void)continuous;
    auto* st = static_cast<MockSpectralRadarState*>(dev);
    if (!st) {
        return -1;
    }
    st->running = true;
    return 0;
}

SC_MOCK_SDK_EXPORT int sr_stopMeasurement(SurgicalCore::HAL::ThorlabsDevHandle dev) {
    auto* st = static_cast<MockSpectralRadarState*>(dev);
    if (!st) {
        return -1;
    }
    st->running = false;
    return 0;
}

SC_MOCK_SDK_EXPORT int sr_acquireVolume(
    SurgicalCore::HAL::ThorlabsDevHandle dev,
    void* out_buf,
    size_t max_bytes,
    SurgicalCore::HAL::ThorlabsVolumeMetadataC* out_meta)
{
    auto* st = static_cast<MockSpectralRadarState*>(dev);
    if (!st || !st->running || !out_buf || !out_meta) {
        return -1;
    }
    if (st->stalled.load(std::memory_order_acquire)) {
        return 0;
    }

    const size_t needed_bytes = st->fringe_u16_mode
                                    ? (kVoxelCount * sizeof(uint16_t))
                                    : (kVoxelCount * sizeof(float));
    if (max_bytes < needed_bytes) {
        return -2;
    }

    if (st->fringe_u16_mode) {
        std::memcpy(out_buf, st->u16_fringe.data(), needed_bytes);
        out_meta->dtype_code = static_cast<uint8_t>(SurgicalCore::HAL::SensorDType::UINT16);
    } else {
        std::memcpy(out_buf, st->float_volume.data(), needed_bytes);
        out_meta->dtype_code = static_cast<uint8_t>(SurgicalCore::HAL::SensorDType::FLOAT32);
    }

    const uint64_t seq = st->frame_seq.fetch_add(1, std::memory_order_relaxed) + 1ULL;
    out_meta->frame_seq           = seq;
    out_meta->hw_timestamp_ns     = steady_now_ns();
    out_meta->dim_x               = kDim;
    out_meta->dim_y               = kDim;
    out_meta->dim_z               = kDim;
    out_meta->channels            = 1U;
    out_meta->ecg_rwave_in_window = 1U;
    out_meta->reserved            = 0U;
    out_meta->voxel_um[0]         = 39.0f;
    out_meta->voxel_um[1]         = 39.0f;
    out_meta->voxel_um[2]         = 15.0f;
    out_meta->confidence          = 0.99f;

    static constexpr float kIdentity16[16] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    std::memcpy(out_meta->T_sensor_to_world, kIdentity16, sizeof(kIdentity16));
    out_meta->pose_delta_um[0] = 0.0f;
    out_meta->pose_delta_um[1] = 0.0f;
    out_meta->pose_delta_um[2] = 0.0f;
    return 1;
}

SC_MOCK_SDK_EXPORT void sr_setMockStall(
    SurgicalCore::HAL::ThorlabsDevHandle dev,
    int stalled)
{
    auto* st = static_cast<MockSpectralRadarState*>(dev);
    if (st) {
        st->stalled.store(stalled != 0, std::memory_order_release);
    }
}

} // extern "C"
