#pragma once

#include "sensor_driver_interface.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <string>

namespace SurgicalCore::HAL::LabImagingDetail {

[[nodiscard]] inline uint64_t monotonic_steady_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

inline void set_error_buf(std::array<char, 128>& buf, const char* msg) noexcept {
    if (!msg) {
        buf[0] = '\0';
        return;
    }
    std::snprintf(buf.data(), buf.size(), "%s", msg);
}

[[nodiscard]] inline size_t dtype_element_size(SensorDType dtype) noexcept {
    switch (dtype) {
        case SensorDType::FLOAT32: return sizeof(float);
        case SensorDType::UINT16:  return sizeof(uint16_t);
        case SensorDType::UINT8:   return sizeof(uint8_t);
        case SensorDType::FLOAT16: return sizeof(uint16_t);
    }
    return 0U;
}

[[nodiscard]] inline SensorDType parse_dtype_string(
    const std::string& val,
    SensorDType fallback) noexcept
{
    if (val == "float32" || val == "FLOAT32" || val == "f32") {
        return SensorDType::FLOAT32;
    }
    if (val == "uint16" || val == "UINT16" || val == "u16") {
        return SensorDType::UINT16;
    }
    if (val == "uint8" || val == "UINT8" || val == "u8") {
        return SensorDType::UINT8;
    }
    if (val == "float16" || val == "FLOAT16" || val == "f16") {
        return SensorDType::FLOAT16;
    }
    return fallback;
}

template <typename FnPtr>
[[nodiscard]] inline bool resolve_dl_symbol(
    void* handle,
    const char* sym_name,
    FnPtr& out_fn,
    std::array<char, 128>& out_err) noexcept
{
    static_assert(sizeof(FnPtr) == sizeof(void*), "Function pointer size must match void*");
    (void)::dlerror();
    void* sym = ::dlsym(handle, sym_name);
    const char* err = ::dlerror();
    if (!sym || err) {
        std::snprintf(out_err.data(), out_err.size(), "Missing symbol: %s", sym_name);
        out_fn = nullptr;
        return false;
    }
    std::memcpy(&out_fn, &sym, sizeof(out_fn));
    return true;
}

struct CommonVolumeMeta {
    uint64_t frame_seq{0};
    uint64_t hw_timestamp_ns{0};
    uint32_t dim_x{0};
    uint32_t dim_y{0};
    uint32_t dim_z{0};
    uint32_t channels{0};
    uint8_t  dtype_code{0};
    bool     ecg_rwave_in_window{true};
    float    voxel_um[3]{0.0f, 0.0f, 0.0f};
    float    confidence{1.0f};
    float    T_sensor_to_world[16]{};
    float    pose_delta_um[3]{0.0f, 0.0f, 0.0f};
};

[[nodiscard]] inline bool validate_and_build_volume_header(
    const CommonVolumeMeta& meta,
    uint64_t now_ns,
    const void* payload_ptr,
    size_t max_payload_bytes,
    uint32_t max_dim_x,
    uint32_t max_dim_y,
    uint32_t max_dim_z,
    uint32_t max_channels,
    SensorModality modality,
    SensorFrameHeader& out_hdr,
    std::array<char, 128>& out_err) noexcept
{
    if (!payload_ptr) {
        set_error_buf(out_err, "Null volume payload pointer");
        return false;
    }
    if (meta.dtype_code > static_cast<uint8_t>(SensorDType::FLOAT16)) {
        set_error_buf(out_err, "Unsupported dtype_code");
        return false;
    }

    const auto dtype = static_cast<SensorDType>(meta.dtype_code);
    const size_t elem_bytes = dtype_element_size(dtype);
    if (elem_bytes == 0U) {
        set_error_buf(out_err, "Invalid dtype element size");
        return false;
    }

    if (meta.dim_x == 0U || meta.dim_y == 0U || meta.dim_z == 0U || meta.channels == 0U) {
        set_error_buf(out_err, "Zero volume dimension rejected");
        return false;
    }
    if ((max_dim_x > 0U && meta.dim_x > max_dim_x) ||
        (max_dim_y > 0U && meta.dim_y > max_dim_y) ||
        (max_dim_z > 0U && meta.dim_z > max_dim_z) ||
        (max_channels > 0U && meta.channels > max_channels)) {
        set_error_buf(out_err, "Volume dimension exceeds configured maximum");
        return false;
    }

    const uint64_t xy = static_cast<uint64_t>(meta.dim_x) * static_cast<uint64_t>(meta.dim_y);
    if (xy > (UINT64_MAX / static_cast<uint64_t>(meta.dim_z))) {
        set_error_buf(out_err, "Volume voxel count overflow");
        return false;
    }
    const uint64_t xyz = xy * static_cast<uint64_t>(meta.dim_z);
    if (xyz > (UINT64_MAX / static_cast<uint64_t>(meta.channels))) {
        set_error_buf(out_err, "Volume channel voxel count overflow");
        return false;
    }
    const uint64_t total_voxels = xyz * static_cast<uint64_t>(meta.channels);
    if (total_voxels > (UINT64_MAX / elem_bytes)) {
        set_error_buf(out_err, "Volume byte size overflow");
        return false;
    }
    const uint64_t total_bytes = total_voxels * elem_bytes;
    if (total_bytes == 0ULL || total_bytes > max_payload_bytes) {
        set_error_buf(out_err, "Volume payload exceeds slab capacity");
        return false;
    }

    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(meta.voxel_um[i]) || meta.voxel_um[i] <= 0.0f) {
            set_error_buf(out_err, "Non-finite or non-positive voxel_um");
            return false;
        }
        if (!std::isfinite(meta.pose_delta_um[i])) {
            set_error_buf(out_err, "Non-finite pose_delta_um");
            return false;
        }
    }
    if (!std::isfinite(meta.confidence) || meta.confidence < 0.0f || meta.confidence > 1.0f) {
        set_error_buf(out_err, "Non-finite or out-of-range confidence");
        return false;
    }
    for (int i = 0; i < 16; ++i) {
        if (!std::isfinite(meta.T_sensor_to_world[i])) {
            set_error_buf(out_err, "Non-finite T_sensor_to_world matrix element");
            return false;
        }
    }

    if (dtype == SensorDType::FLOAT32) {
        const auto* voxels = static_cast<const float*>(payload_ptr);
        for (uint64_t i = 0; i < total_voxels; ++i) {
            if (!std::isfinite(voxels[i])) {
                set_error_buf(out_err, "Non-finite (NaN/Inf) FLOAT32 voxel rejected");
                return false;
            }
        }
    }

    SensorFrameHeader hdr{};
    hdr.hw_timestamp_ns     = (meta.hw_timestamp_ns != 0ULL) ? meta.hw_timestamp_ns : now_ns;
    hdr.frame_seq           = meta.frame_seq;
    hdr.modality            = modality;
    hdr.dtype_code          = meta.dtype_code;
    hdr.ecg_rwave_in_window = meta.ecg_rwave_in_window;
    hdr.dims[0]             = meta.dim_x;
    hdr.dims[1]             = meta.dim_y;
    hdr.dims[2]             = meta.dim_z;
    hdr.dims[3]             = meta.channels;
    for (int i = 0; i < 3; ++i) {
        hdr.voxel_um[i]      = meta.voxel_um[i];
        hdr.pose_delta_um[i] = meta.pose_delta_um[i];
    }
    for (int i = 0; i < 16; ++i) {
        hdr.T_sensor_to_world[i] = meta.T_sensor_to_world[i];
    }
    hdr.confidence         = meta.confidence;
    hdr.zero_copy_data_ptr = payload_ptr;
    hdr.data_bytes         = total_bytes;

    out_hdr = hdr;
    return true;
}

} // namespace SurgicalCore::HAL::LabImagingDetail
