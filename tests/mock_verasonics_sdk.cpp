#include "lab_adapters/verasonics_us_driver.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <vector>

#if defined(__GNUC__) || defined(__clang__)
#define SC_MOCK_SDK_EXPORT __attribute__((visibility("default")))
#else
#define SC_MOCK_SDK_EXPORT
#endif

namespace {

constexpr uint32_t kDim = 64U;
constexpr size_t   kVoxelCount = static_cast<size_t>(kDim) * kDim * kDim;

struct MockVerasonicsState {
    bool                  running{false};
    std::atomic<bool>     stalled{false};
    std::atomic<uint64_t> frame_seq{0};
    std::vector<float>    float_volume;
};

uint64_t steady_now_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

void populate_synthetic_us_volume(std::vector<float>& vol) {
    vol.resize(kVoxelCount);
    for (uint32_t z = 0; z < kDim; ++z) {
        float val = 0.04f;
        if (z >= 48U) {
            val = 0.96f; // Critical deep vessel / safety floor
        } else if (z >= 12U && z <= 26U) {
            val = 0.88f; // Target acoustic pathology band
        } else if (z >= 27U) {
            val = 0.25f; // Healthy parenchyma
        }
        const size_t z_off = static_cast<size_t>(z) * kDim * kDim;
        for (size_t xy = 0; xy < kDim * kDim; ++xy) {
            vol[z_off + xy] = val;
        }
    }
}

} // namespace

extern "C" {

SC_MOCK_SDK_EXPORT SurgicalCore::HAL::VerasonicsHandle vsnx_openSession(
    const char* device_uri,
    int* out_err)
{
    (void)device_uri;
    if (out_err) {
        *out_err = 0;
    }
    auto* st = new MockVerasonicsState();
    populate_synthetic_us_volume(st->float_volume);
    return static_cast<SurgicalCore::HAL::VerasonicsHandle>(st);
}

SC_MOCK_SDK_EXPORT void vsnx_closeSession(SurgicalCore::HAL::VerasonicsHandle handle) {
    auto* st = static_cast<MockVerasonicsState*>(handle);
    delete st;
}

SC_MOCK_SDK_EXPORT int vsnx_startSequence(
    SurgicalCore::HAL::VerasonicsHandle handle,
    int continuous)
{
    (void)continuous;
    auto* st = static_cast<MockVerasonicsState*>(handle);
    if (!st) {
        return -1;
    }
    st->running = true;
    return 0;
}

SC_MOCK_SDK_EXPORT int vsnx_stopSequence(SurgicalCore::HAL::VerasonicsHandle handle) {
    auto* st = static_cast<MockVerasonicsState*>(handle);
    if (!st) {
        return -1;
    }
    st->running = false;
    return 0;
}

SC_MOCK_SDK_EXPORT int vsnx_acquireVolume(
    SurgicalCore::HAL::VerasonicsHandle handle,
    void* out_buf,
    size_t max_bytes,
    SurgicalCore::HAL::VerasonicsVolumeMetadataC* out_meta)
{
    auto* st = static_cast<MockVerasonicsState*>(handle);
    if (!st || !st->running || !out_buf || !out_meta) {
        return -1;
    }
    if (st->stalled.load(std::memory_order_acquire)) {
        return 0;
    }

    const size_t needed_bytes = kVoxelCount * sizeof(float);
    if (max_bytes < needed_bytes) {
        return -2;
    }

    std::memcpy(out_buf, st->float_volume.data(), needed_bytes);

    const uint64_t seq = st->frame_seq.fetch_add(1, std::memory_order_relaxed) + 1ULL;
    out_meta->frame_seq           = seq;
    out_meta->hw_timestamp_ns     = steady_now_ns();
    out_meta->dim_x               = kDim;
    out_meta->dim_y               = kDim;
    out_meta->dim_z               = kDim;
    out_meta->channels            = 1U;
    out_meta->dtype_code          = static_cast<uint8_t>(SurgicalCore::HAL::SensorDType::FLOAT32);
    out_meta->ecg_rwave_in_window = 1U;
    out_meta->reserved            = 0U;
    out_meta->voxel_um[0]         = 250.0f;
    out_meta->voxel_um[1]         = 250.0f;
    out_meta->voxel_um[2]         = 250.0f;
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

SC_MOCK_SDK_EXPORT void vsnx_setMockStall(
    SurgicalCore::HAL::VerasonicsHandle handle,
    int stalled)
{
    auto* st = static_cast<MockVerasonicsState*>(handle);
    if (st) {
        st->stalled.store(stalled != 0, std::memory_order_release);
    }
}

} // extern "C"
