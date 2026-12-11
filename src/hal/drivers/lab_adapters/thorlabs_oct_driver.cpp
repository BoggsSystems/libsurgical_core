#include "lab_adapters/thorlabs_oct_driver.hpp"
#include "hal_driver_registry.hpp"
#include "lab_imaging_common.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>

namespace SurgicalCore::HAL {

ThorlabsOctDriver::ThorlabsOctDriver(ThorlabsOctConfig cfg)
    : cfg_(std::move(cfg))
{
    last_error_[0] = '\0';
}

ThorlabsOctDriver::~ThorlabsOctDriver() {
    stop();
}

bool ThorlabsOctDriver::load_sdk_symbols() {
    if (cfg_.injected_api.is_complete()) {
        api_ = cfg_.injected_api;
        using_injected_api_ = true;
        return true;
    }

    using_injected_api_ = false;
    if (cfg_.sdk_library_path.empty()) {
        LabImagingDetail::set_error_buf(
            last_error_, "No sdk_library_path or injected ThorlabsSpectralRadarApi provided");
        return false;
    }

    (void)::dlerror();
    dl_handle_ = ::dlopen(cfg_.sdk_library_path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!dl_handle_) {
        const char* err = ::dlerror();
        LabImagingDetail::set_error_buf(last_error_, err ? err : "dlopen failed");
        return false;
    }

    ThorlabsSpectralRadarApi loaded{};
    if (!LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymInitDevice, loaded.initDevice, last_error_) ||
        !LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymCloseDevice, loaded.closeDevice, last_error_) ||
        !LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymStartMeasurement, loaded.startMeasurement, last_error_) ||
        !LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymStopMeasurement, loaded.stopMeasurement, last_error_) ||
        !LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymAcquireVolume, loaded.acquireVolume, last_error_)) {
        unload_sdk();
        return false;
    }

    api_ = loaded;
    return true;
}

void ThorlabsOctDriver::unload_sdk() {
    if (dev_handle_ && api_.closeDevice) {
        api_.closeDevice(dev_handle_);
    }
    dev_handle_ = nullptr;
    api_ = ThorlabsSpectralRadarApi{};
    if (dl_handle_) {
        (void)::dlclose(dl_handle_);
        dl_handle_ = nullptr;
    }
    using_injected_api_ = false;
}

bool ThorlabsOctDriver::start() {
    if (is_running()) {
        return true;
    }

    last_error_[0] = '\0';
    const size_t elem_size = std::max<size_t>(
        LabImagingDetail::dtype_element_size(cfg_.expected_dtype), sizeof(float));
    const uint64_t computed_bytes =
        static_cast<uint64_t>(std::max(1U, cfg_.max_dim_x)) *
        static_cast<uint64_t>(std::max(1U, cfg_.max_dim_y)) *
        static_cast<uint64_t>(std::max(1U, cfg_.max_dim_z)) *
        static_cast<uint64_t>(std::max(1U, cfg_.max_channels)) *
        static_cast<uint64_t>(elem_size);

    slab_capacity_bytes_ = (cfg_.max_slab_bytes > 0U)
                               ? cfg_.max_slab_bytes
                               : static_cast<size_t>(computed_bytes);
    if (slab_capacity_bytes_ == 0U) {
        LabImagingDetail::set_error_buf(last_error_, "Invalid zero slab capacity");
        return false;
    }

    for (auto& slab : slabs_) {
        slab.assign(slab_capacity_bytes_, 0U);
    }
    slab_cursor_ = 0U;
    completed_ring_.reset();

    if (!load_sdk_symbols()) {
        return false;
    }

    int init_err = 0;
    dev_handle_ = api_.initDevice(cfg_.device_uri.c_str(), &init_err);
    if (!dev_handle_ || init_err != 0) {
        std::snprintf(last_error_.data(), last_error_.size(),
                      "sr_initDevice failed (err=%d)", init_err);
        unload_sdk();
        return false;
    }

    const int start_rc = api_.startMeasurement(dev_handle_, 1);
    if (start_rc != 0) {
        std::snprintf(last_error_.data(), last_error_.size(),
                      "sr_startMeasurement failed (rc=%d)", start_rc);
        unload_sdk();
        return false;
    }

    running_.store(true, std::memory_order_release);
    if (cfg_.spawn_rx_thread) {
        rx_thread_ = std::thread(&ThorlabsOctDriver::rx_thread_loop, this);
    }
    return true;
}

void ThorlabsOctDriver::stop() {
    running_.store(false, std::memory_order_release);
    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
    if (dev_handle_ && api_.stopMeasurement) {
        (void)api_.stopMeasurement(dev_handle_);
    }
    unload_sdk();
}

bool ThorlabsOctDriver::acquire_one_into_ring() noexcept {
    if (!dev_handle_ || !api_.acquireVolume) {
        return false;
    }

    SensorFrameHeader* slot = completed_ring_.claim_write_slot();
    if (!slot) {
        return false;
    }

    auto& slab = slabs_[slab_cursor_];
    ThorlabsVolumeMetadataC meta{};
    const int rc = api_.acquireVolume(dev_handle_, slab.data(), slab_capacity_bytes_, &meta);
    if (rc <= 0) {
        if (rc < 0) {
            rejected_frames_.fetch_add(1, std::memory_order_relaxed);
            LabImagingDetail::set_error_buf(last_error_, "sr_acquireVolume returned error");
        }
        return false;
    }

    LabImagingDetail::CommonVolumeMeta common{};
    common.frame_seq           = meta.frame_seq;
    common.hw_timestamp_ns     = meta.hw_timestamp_ns;
    common.dim_x               = meta.dim_x;
    common.dim_y               = meta.dim_y;
    common.dim_z               = meta.dim_z;
    common.channels            = meta.channels;
    common.dtype_code          = meta.dtype_code;
    common.ecg_rwave_in_window = (meta.ecg_rwave_in_window != 0U);
    common.confidence          = meta.confidence;
    for (int i = 0; i < 3; ++i) {
        common.voxel_um[i] = (meta.voxel_um[i] == 0.0f) ? cfg_.default_voxel_um[i] : meta.voxel_um[i];
        common.pose_delta_um[i] = meta.pose_delta_um[i];
    }
    for (int i = 0; i < 16; ++i) {
        common.T_sensor_to_world[i] = meta.T_sensor_to_world[i];
    }

    SensorFrameHeader hdr{};
    if (!LabImagingDetail::validate_and_build_volume_header(
            common,
            LabImagingDetail::monotonic_steady_ns(),
            slab.data(),
            slab_capacity_bytes_,
            cfg_.max_dim_x,
            cfg_.max_dim_y,
            cfg_.max_dim_z,
            cfg_.max_channels,
            SensorModality::OCT_VOLUMETRIC,
            hdr,
            last_error_)) {
        rejected_frames_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    *slot = hdr;
    completed_ring_.commit_write_slot();
    slab_cursor_ = (slab_cursor_ + 1U) % static_cast<uint32_t>(kSlabPoolSize);
    frames_ingested_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

void ThorlabsOctDriver::rx_thread_loop() {
    while (running_.load(std::memory_order_acquire)) {
        if (!acquire_one_into_ring()) {
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    }
}

bool ThorlabsOctDriver::poll_next_frame(SensorFrameHeader& out_frame) {
    if (!is_running()) {
        return false;
    }

    if (const SensorFrameHeader* queued = completed_ring_.peek()) {
        out_frame = *queued;
        completed_ring_.consume();
        return true;
    }

    if (!cfg_.spawn_rx_thread) {
        if (acquire_one_into_ring()) {
            if (const SensorFrameHeader* queued = completed_ring_.peek()) {
                out_frame = *queued;
                completed_ring_.consume();
                return true;
            }
        }
    }
    return false;
}

std::shared_ptr<ThorlabsOctDriver> create_thorlabs_oct_from_json(const std::string& json_config) {
    JsonConfigParser p(json_config);
    ThorlabsOctConfig cfg{};
    cfg.sdk_library_path = p.get_string("sdk_library_path", cfg.sdk_library_path);
    cfg.device_uri       = p.get_string("device_uri", cfg.device_uri);
    cfg.expected_dtype   = LabImagingDetail::parse_dtype_string(
        p.get_string("dtype", "float32"), cfg.expected_dtype);
    cfg.max_dim_x        = static_cast<uint32_t>(p.get_uint("max_dim_x", cfg.max_dim_x));
    cfg.max_dim_y        = static_cast<uint32_t>(p.get_uint("max_dim_y", cfg.max_dim_y));
    cfg.max_dim_z        = static_cast<uint32_t>(p.get_uint("max_dim_z", cfg.max_dim_z));
    cfg.max_channels     = static_cast<uint32_t>(p.get_uint("max_channels", cfg.max_channels));
    cfg.max_slab_bytes   = static_cast<size_t>(p.get_uint("max_slab_bytes", cfg.max_slab_bytes));
    cfg.nominal_rate_hz  = static_cast<uint32_t>(p.get_uint("nominal_rate_hz", cfg.nominal_rate_hz));
    cfg.spawn_rx_thread  = p.get_bool("spawn_rx_thread", cfg.spawn_rx_thread);
    cfg.default_voxel_um[0] = p.get_float("voxel_um_x", cfg.default_voxel_um[0]);
    cfg.default_voxel_um[1] = p.get_float("voxel_um_y", cfg.default_voxel_um[1]);
    cfg.default_voxel_um[2] = p.get_float("voxel_um_z", cfg.default_voxel_um[2]);
    return std::make_shared<ThorlabsOctDriver>(std::move(cfg));
}

} // namespace SurgicalCore::HAL
