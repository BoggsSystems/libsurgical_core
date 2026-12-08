#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace SurgicalCore::HAL {

enum class SensorModality : uint8_t {
    OCT_VOLUMETRIC      = 0,
    ULTRASOUND_3D_PA    = 1,
    STEREO_RGBD_CV      = 2,
    FLUORESCENCE_HYPER  = 3,
    OPTICAL_TRACKER_6D  = 4,
    FORCE_BIO_TELEMETRY = 5
};

enum class SensorDType : uint8_t {
    FLOAT32 = 0,
    UINT16  = 1,
    UINT8   = 2,
    FLOAT16 = 3
};

/**
 * @brief Cache-aligned universal multi-modal sensor frame descriptor (<= 3 cache lines = 192 bytes).
 *
 * Carries zero-copy volumetric tensor pointers alongside rigid 6-DoF sensor-to-world pose,
 * differential tracking residual, contact force, and cardiac R-wave synchronization telemetry.
 */
struct alignas(64) SensorFrameHeader {
    uint64_t       hw_timestamp_ns{0};
    uint64_t       frame_seq{0};
    uint8_t        slot_id{0};
    SensorModality modality{SensorModality::OCT_VOLUMETRIC};
    uint8_t        dtype_code{static_cast<uint8_t>(SensorDType::FLOAT32)};
    bool           ecg_rwave_in_window{true};
    uint32_t       dims[4]{0, 0, 0, 0};
    float          voxel_um[3]{39.0f, 39.0f, 15.0f};
    float          T_sensor_to_world[16]{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    float          pose_delta_um[3]{0.0f, 0.0f, 0.0f};
    float          confidence{1.0f};
    float          force_newtons{0.0f};
    const void*    zero_copy_data_ptr{nullptr};
    uint64_t       data_bytes{0};
};

static_assert(sizeof(SensorFrameHeader) <= 192,
              "SensorFrameHeader must be <= 192 bytes (3 cache lines)");

class ISensorDriver {
public:
    virtual ~ISensorDriver() = default;

    [[nodiscard]] virtual std::string driver_name() const = 0;
    [[nodiscard]] virtual SensorModality modality() const noexcept = 0;
    [[nodiscard]] virtual uint32_t nominal_rate_hz() const noexcept = 0;
    [[nodiscard]] virtual bool is_volumetric() const noexcept = 0;

    virtual bool start() = 0;
    virtual void stop() = 0;
    [[nodiscard]] virtual bool is_running() const noexcept = 0;

    /// Polls the latest available frame into out_frame without copying volumetric voxel slabs.
    virtual bool poll_next_frame(SensorFrameHeader& out_frame) = 0;
};

class IVirtualSensorTwin : public ISensorDriver {
public:
    ~IVirtualSensorTwin() override = default;

    // Deterministic hardware-in-the-loop (HIL) safety fault injection hooks
    virtual void inject_motion_spike_um(float dx_um, float dy_um, float dz_um) = 0;
    virtual void inject_confidence_dropout(float conf) = 0;
    virtual void inject_force_spike_n(float force_n) = 0;
    virtual void inject_ecg_window_state(bool in_window) = 0;
    virtual void clear_fault_injections() = 0;
};

} // namespace SurgicalCore::HAL
