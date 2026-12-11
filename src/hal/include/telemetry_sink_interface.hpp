#pragma once

#include "fpga_bus_interface.hpp"
#include "sensor_driver_interface.hpp"
#include "sensor_multiplexer_ring.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace SurgicalCore::HAL {

struct alignas(64) TelemetryTransformPacket {
    uint64_t timestamp_ns{0};
    uint64_t frame_seq{0};
    std::array<char, 32> device_name{"SurgicalCore_EE"};
    std::array<float, 16> T_matrix{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    }; // Row-major 4x4, translation in mm at [3], [7], [11]
    std::array<float, 3> target_world_mm{0.0f, 0.0f, 0.0f};
    std::array<float, 3> clamped_actuator_mm{0.0f, 0.0f, 0.0f};
    std::array<float, 6> wrench_6d{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float registration_residual_um{0.0f};
    int32_t min_sdf_um{0};
    bool actuation_gate{false};
    bool workspace_clamped{false};
};

struct alignas(64) TelemetryStatusPacket {
    uint64_t timestamp_ns{0};
    uint64_t frame_seq{0};
    InterlockCause interlock_cause{InterlockCause::NONE};
    bool interlock_cleared{true};
    bool has_stale_sensor{false};
    uint8_t stale_slot_mask{0};
    float min_tracking_confidence{1.0f};
    std::array<char, 64> status_message{"NOMINAL"};
};

struct alignas(64) TelemetryImageSlicePacket {
    static constexpr size_t kMaxInlineSliceBytes = 64U * 64U * sizeof(float);

    uint64_t timestamp_ns{0};
    uint64_t frame_seq{0};
    std::array<char, 32> device_name{"SurgicalCore_Slice"};
    uint32_t width{0};
    uint32_t height{0};
    uint32_t channels{1};
    SensorModality modality{SensorModality::OCT_VOLUMETRIC};
    SensorDType dtype{SensorDType::FLOAT32};
    std::array<float, 3> pixel_spacing_mm{0.039f, 0.039f, 0.015f};
    std::array<float, 16> T_image_to_world{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    uint32_t payload_bytes{0};
    std::array<uint8_t, kMaxInlineSliceBytes> payload{};
};

/**
 * @brief Non-blocking, zero-allocation real-time telemetry sink contract.
 *
 * Implementations (OpenIGTLinkServerSink, Ros2CrtkTelemetrySink) enqueue packets
 * onto pre-allocated lock-free SPSC rings and perform network/DDS I/O on a
 * background thread.
 */
class ITelemetrySink {
public:
    virtual ~ITelemetrySink() = default;

    [[nodiscard]] virtual std::string sink_name() const = 0;

    virtual bool start() = 0;
    virtual void stop() = 0;
    [[nodiscard]] virtual bool is_running() const noexcept = 0;

    virtual bool publish_transform(const TelemetryTransformPacket& pkt) noexcept = 0;
    virtual bool publish_status(const TelemetryStatusPacket& pkt) noexcept = 0;
    virtual bool publish_image_slice(const TelemetryImageSlicePacket& pkt) noexcept = 0;

    /// Zero-allocation extraction of the central axial slice from a FusedMultimodalSnapshot.
    static bool extract_central_slice_from_snapshot(
        const FusedMultimodalSnapshot& snap,
        TelemetryImageSlicePacket& out_slice) noexcept
    {
        if (!snap.has_volumetric_frame || snap.primary_volume.zero_copy_data_ptr == nullptr) {
            return false;
        }
        const auto& vol = snap.primary_volume;
        const uint32_t dim_x = vol.dims[0];
        const uint32_t dim_y = vol.dims[1];
        const uint32_t dim_z = std::max<uint32_t>(1U, vol.dims[2]);
        const uint32_t ch    = std::max<uint32_t>(1U, vol.dims[3]);
        if (dim_x == 0U || dim_y == 0U) {
            return false;
        }

        size_t elem_size = sizeof(float);
        const auto dtype = static_cast<SensorDType>(vol.dtype_code);
        switch (dtype) {
            case SensorDType::FLOAT32: elem_size = 4U; break;
            case SensorDType::UINT16:
            case SensorDType::FLOAT16: elem_size = 2U; break;
            case SensorDType::UINT8:   elem_size = 1U; break;
            default: return false;
        }

        const size_t full_slice_bytes =
            static_cast<size_t>(dim_x) * static_cast<size_t>(dim_y) * static_cast<size_t>(ch) * elem_size;
        if (full_slice_bytes == 0U ||
            full_slice_bytes > TelemetryImageSlicePacket::kMaxInlineSliceBytes) {
            return false;
        }

        const uint32_t mid_z = dim_z / 2U;
        const size_t slice_offset_bytes = static_cast<size_t>(mid_z) * full_slice_bytes;
        if (vol.data_bytes > 0ULL &&
            slice_offset_bytes + full_slice_bytes > static_cast<size_t>(vol.data_bytes)) {
            return false;
        }

        out_slice.timestamp_ns = (vol.hw_timestamp_ns != 0ULL) ? vol.hw_timestamp_ns : snap.latest_timestamp_ns;
        out_slice.frame_seq = vol.frame_seq;
        out_slice.width = dim_x;
        out_slice.height = dim_y;
        out_slice.channels = ch;
        out_slice.modality = vol.modality;
        out_slice.dtype = dtype;
        out_slice.pixel_spacing_mm[0] = vol.voxel_um[0] * 1.0e-3f;
        out_slice.pixel_spacing_mm[1] = vol.voxel_um[1] * 1.0e-3f;
        out_slice.pixel_spacing_mm[2] = vol.voxel_um[2] * 1.0e-3f;
        std::copy(std::begin(vol.T_sensor_to_world),
                  std::end(vol.T_sensor_to_world),
                  out_slice.T_image_to_world.begin());
        out_slice.payload_bytes = static_cast<uint32_t>(full_slice_bytes);

        const auto* src = static_cast<const uint8_t*>(vol.zero_copy_data_ptr) + slice_offset_bytes;
        std::memcpy(out_slice.payload.data(), src, full_slice_bytes);
        return true;
    }
};

} // namespace SurgicalCore::HAL
