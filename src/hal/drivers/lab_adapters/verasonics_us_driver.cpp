#include "lab_adapters/verasonics_us_driver.hpp"
#include "hal_driver_registry.hpp"
#include "lab_imaging_common.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace SurgicalCore::HAL {

namespace {

[[nodiscard]] size_t align_up_64(size_t v) noexcept {
    return (v + 63U) & ~static_cast<size_t>(63U);
}

[[nodiscard]] bool is_valid_posix_shm_name(const std::string& name) noexcept {
    return !name.empty() && name.front() == '/' &&
           name.size() <= VerasonicsUsDriver::kMaxPosixShmNameLen;
}

} // namespace

VerasonicsUsDriver::VerasonicsUsDriver(VerasonicsUsConfig cfg)
    : cfg_(std::move(cfg))
{
    last_error_[0] = '\0';
}

VerasonicsUsDriver::~VerasonicsUsDriver() {
    stop();
}

bool VerasonicsUsDriver::load_sdk_symbols() {
    if (cfg_.injected_api.is_complete()) {
        api_ = cfg_.injected_api;
        using_injected_api_ = true;
        return true;
    }

    using_injected_api_ = false;
    if (cfg_.sdk_library_path.empty()) {
        LabImagingDetail::set_error_buf(
            last_error_, "No sdk_library_path or injected VerasonicsVantageApi provided");
        return false;
    }

    (void)::dlerror();
    dl_handle_ = ::dlopen(cfg_.sdk_library_path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!dl_handle_) {
        const char* err = ::dlerror();
        LabImagingDetail::set_error_buf(last_error_, err ? err : "dlopen failed");
        return false;
    }

    VerasonicsVantageApi loaded{};
    if (!LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymOpenSession, loaded.openSession, last_error_) ||
        !LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymCloseSession, loaded.closeSession, last_error_) ||
        !LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymStartSequence, loaded.startSequence, last_error_) ||
        !LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymStopSequence, loaded.stopSequence, last_error_) ||
        !LabImagingDetail::resolve_dl_symbol(dl_handle_, kSymAcquireVolume, loaded.acquireVolume, last_error_)) {
        unload_sdk();
        return false;
    }

    api_ = loaded;
    return true;
}

void VerasonicsUsDriver::unload_sdk() {
    if (sdk_handle_ && api_.closeSession) {
        api_.closeSession(sdk_handle_);
    }
    sdk_handle_ = nullptr;
    api_ = VerasonicsVantageApi{};
    if (dl_handle_) {
        (void)::dlclose(dl_handle_);
        dl_handle_ = nullptr;
    }
    using_injected_api_ = false;
}

bool VerasonicsUsDriver::start_c_sdk() {
    if (!load_sdk_symbols()) {
        return false;
    }

    int open_err = 0;
    sdk_handle_ = api_.openSession(cfg_.device_uri.c_str(), &open_err);
    if (!sdk_handle_ || open_err != 0) {
        std::snprintf(last_error_.data(), last_error_.size(),
                      "vsnx_openSession failed (err=%d)", open_err);
        unload_sdk();
        return false;
    }

    const int start_rc = api_.startSequence(sdk_handle_, 1);
    if (start_rc != 0) {
        std::snprintf(last_error_.data(), last_error_.size(),
                      "vsnx_startSequence failed (rc=%d)", start_rc);
        unload_sdk();
        return false;
    }

    return true;
}

void VerasonicsUsDriver::stop_c_sdk() {
    if (sdk_handle_ && api_.stopSequence) {
        (void)api_.stopSequence(sdk_handle_);
    }
    unload_sdk();
}

bool VerasonicsUsDriver::start_posix_shm() {
    if (!is_valid_posix_shm_name(cfg_.shm_name)) {
        LabImagingDetail::set_error_buf(
            last_error_, "Invalid POSIX shm_name (must start with '/' and be <= 30 chars)");
        return false;
    }

    const uint32_t slots = std::clamp<uint32_t>(cfg_.shm_ring_slots, 1U, 8U);
    const size_t slot_bytes = align_up_64(
        (cfg_.shm_slot_bytes > 0U) ? cfg_.shm_slot_bytes : slab_capacity_bytes_);
    const size_t hdr_bytes = align_up_64(sizeof(VantageShmControlHeader));
    const size_t total_bytes = hdr_bytes + static_cast<size_t>(slots) * slot_bytes;

    const int oflag = O_RDWR | (cfg_.create_shm_if_missing ? O_CREAT : 0);
    shm_fd_ = ::shm_open(cfg_.shm_name.c_str(), oflag, 0666);
    if (shm_fd_ < 0) {
        LabImagingDetail::set_error_buf(last_error_, "shm_open failed");
        return false;
    }

    struct stat st{};
    if (::fstat(shm_fd_, &st) < 0) {
        LabImagingDetail::set_error_buf(last_error_, "fstat on shm_fd failed");
        ::close(shm_fd_);
        shm_fd_ = -1;
        return false;
    }

    bool newly_created = false;
    if (st.st_size == 0) {
        if (::ftruncate(shm_fd_, static_cast<off_t>(total_bytes)) < 0) {
            LabImagingDetail::set_error_buf(last_error_, "ftruncate on shm_fd failed");
            ::close(shm_fd_);
            shm_fd_ = -1;
            if (cfg_.unlink_shm_on_stop) {
                (void)::shm_unlink(cfg_.shm_name.c_str());
            }
            return false;
        }
        newly_created = true;
        shm_total_bytes_ = total_bytes;
    } else {
        shm_total_bytes_ = static_cast<size_t>(st.st_size);
        if (shm_total_bytes_ < hdr_bytes + 64U) {
            LabImagingDetail::set_error_buf(last_error_, "Existing Vantage SHM segment too small");
            ::close(shm_fd_);
            shm_fd_ = -1;
            return false;
        }
    }

    void* mapped = ::mmap(nullptr, shm_total_bytes_, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
    if (mapped == MAP_FAILED) {
        LabImagingDetail::set_error_buf(last_error_, "mmap failed on Vantage SHM");
        ::close(shm_fd_);
        shm_fd_ = -1;
        shm_total_bytes_ = 0U;
        return false;
    }

    shm_base_ = mapped;
    auto* ctrl = static_cast<VantageShmControlHeader*>(shm_base_);
    const bool magic_ok = (std::memcmp(ctrl->magic, kVantageShmMagic, 8) == 0);
    if (newly_created || (!magic_ok && cfg_.create_shm_if_missing)) {
        std::memset(shm_base_, 0, hdr_bytes);
        std::memcpy(ctrl->magic, kVantageShmMagic, 8);
        ctrl->slot_count            = slots;
        ctrl->slot_capacity_bytes   = static_cast<uint32_t>(slot_bytes);
        ctrl->payload_region_offset = hdr_bytes;
        ctrl->published_frame_seq.store(0ULL, std::memory_order_release);
        ctrl->published_slot_index.store(0U, std::memory_order_release);
    } else if (!magic_ok) {
        LabImagingDetail::set_error_buf(last_error_, "Invalid Vantage SHM magic header");
        stop_posix_shm();
        return false;
    }

    last_consumed_seq_ = 0ULL;
    return true;
}

void VerasonicsUsDriver::stop_posix_shm() {
    if (shm_base_ && shm_base_ != MAP_FAILED) {
        ::munmap(shm_base_, shm_total_bytes_);
    }
    shm_base_ = nullptr;
    shm_total_bytes_ = 0U;
    if (shm_fd_ >= 0) {
        ::close(shm_fd_);
        shm_fd_ = -1;
    }
    if (cfg_.unlink_shm_on_stop && is_valid_posix_shm_name(cfg_.shm_name)) {
        (void)::shm_unlink(cfg_.shm_name.c_str());
    }
}

bool VerasonicsUsDriver::start() {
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

    const bool ok = (cfg_.backend == VerasonicsTransportBackend::POSIX_SHM_VANTAGE)
                        ? start_posix_shm()
                        : start_c_sdk();
    if (!ok) {
        return false;
    }

    running_.store(true, std::memory_order_release);
    if (cfg_.spawn_rx_thread) {
        rx_thread_ = std::thread(&VerasonicsUsDriver::rx_thread_loop, this);
    }
    return true;
}

void VerasonicsUsDriver::stop() {
    running_.store(false, std::memory_order_release);
    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
    if (cfg_.backend == VerasonicsTransportBackend::POSIX_SHM_VANTAGE) {
        stop_posix_shm();
    } else {
        stop_c_sdk();
    }
}

bool VerasonicsUsDriver::acquire_c_sdk_into_ring() noexcept {
    if (!sdk_handle_ || !api_.acquireVolume) {
        return false;
    }

    SensorFrameHeader* slot = completed_ring_.claim_write_slot();
    if (!slot) {
        return false;
    }

    auto& slab = slabs_[slab_cursor_];
    VerasonicsVolumeMetadataC meta{};
    const int rc = api_.acquireVolume(sdk_handle_, slab.data(), slab_capacity_bytes_, &meta);
    if (rc <= 0) {
        if (rc < 0) {
            rejected_frames_.fetch_add(1, std::memory_order_relaxed);
            LabImagingDetail::set_error_buf(last_error_, "vsnx_acquireVolume returned error");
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
            SensorModality::ULTRASOUND_3D_PA,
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

bool VerasonicsUsDriver::poll_posix_shm_into_ring() noexcept {
    if (!shm_base_) {
        return false;
    }

    const auto* ctrl = static_cast<const VantageShmControlHeader*>(shm_base_);
    const uint64_t pub_seq = ctrl->published_frame_seq.load(std::memory_order_acquire);
    if (pub_seq == 0ULL || pub_seq <= last_consumed_seq_) {
        return false;
    }

    const uint32_t slot_idx = ctrl->published_slot_index.load(std::memory_order_acquire);
    if (slot_idx >= ctrl->slot_count || slot_idx >= 8U) {
        rejected_frames_.fetch_add(1, std::memory_order_relaxed);
        LabImagingDetail::set_error_buf(last_error_, "Invalid Vantage SHM slot index");
        return false;
    }

    const auto& desc = ctrl->slots[slot_idx];
    const uint64_t v1 = desc.commit_version.load(std::memory_order_acquire);
    if ((v1 & 1ULL) != 0ULL) {
        torn_reads_.fetch_add(1, std::memory_order_relaxed);
        LabImagingDetail::set_error_buf(last_error_, "Seqlock torn read (odd commit_version)");
        return false;
    }

    std::atomic_thread_fence(std::memory_order_acquire);
    LabImagingDetail::CommonVolumeMeta common{};
    common.frame_seq           = desc.frame_seq;
    common.hw_timestamp_ns     = desc.hw_timestamp_ns;
    common.dim_x               = desc.dim_x;
    common.dim_y               = desc.dim_y;
    common.dim_z               = desc.dim_z;
    common.channels            = desc.channels;
    common.dtype_code          = desc.dtype_code;
    common.ecg_rwave_in_window = (desc.ecg_rwave_in_window != 0U);
    common.confidence          = desc.confidence;
    for (int i = 0; i < 3; ++i) {
        common.voxel_um[i]      = (desc.voxel_um[i] == 0.0f) ? cfg_.default_voxel_um[i] : desc.voxel_um[i];
        common.pose_delta_um[i] = desc.pose_delta_um[i];
    }
    for (int i = 0; i < 16; ++i) {
        common.T_sensor_to_world[i] = desc.T_sensor_to_world[i];
    }
    const uint32_t payload_bytes = desc.payload_bytes;
    const uint64_t slot_cap      = ctrl->slot_capacity_bytes;
    const uint64_t payload_off   = ctrl->payload_region_offset;

    std::atomic_thread_fence(std::memory_order_acquire);
    const uint64_t v2 = desc.commit_version.load(std::memory_order_acquire);
    if (v1 != v2 || (v2 & 1ULL) != 0ULL) {
        torn_reads_.fetch_add(1, std::memory_order_relaxed);
        LabImagingDetail::set_error_buf(last_error_, "Seqlock torn read (version changed)");
        return false;
    }

    if (common.frame_seq == 0ULL || common.frame_seq <= last_consumed_seq_) {
        return false;
    }

    const size_t slot_offset =
        static_cast<size_t>(payload_off) + static_cast<size_t>(slot_idx) * static_cast<size_t>(slot_cap);
    if (payload_bytes == 0U ||
        static_cast<uint64_t>(payload_bytes) > slot_cap ||
        slot_offset > shm_total_bytes_ ||
        static_cast<size_t>(payload_bytes) > (shm_total_bytes_ - slot_offset)) {
        last_consumed_seq_ = pub_seq;
        rejected_frames_.fetch_add(1, std::memory_order_relaxed);
        LabImagingDetail::set_error_buf(last_error_, "SHM payload bounds out of range");
        return false;
    }

    SensorFrameHeader* ring_slot = completed_ring_.claim_write_slot();
    if (!ring_slot) {
        return false;
    }

    const void* payload_ptr = static_cast<const uint8_t*>(shm_base_) + slot_offset;
    SensorFrameHeader hdr{};
    const bool valid = LabImagingDetail::validate_and_build_volume_header(
        common,
        LabImagingDetail::monotonic_steady_ns(),
        payload_ptr,
        payload_bytes,
        cfg_.max_dim_x,
        cfg_.max_dim_y,
        cfg_.max_dim_z,
        cfg_.max_channels,
        SensorModality::ULTRASOUND_3D_PA,
        hdr,
        last_error_);

    // Re-check seqlock after payload scan so concurrent overwrite is treated as torn read
    std::atomic_thread_fence(std::memory_order_acquire);
    const uint64_t v3 = desc.commit_version.load(std::memory_order_acquire);
    if (v3 != v1) {
        torn_reads_.fetch_add(1, std::memory_order_relaxed);
        LabImagingDetail::set_error_buf(last_error_, "Seqlock torn read during payload check");
        return false;
    }

    if (!valid || hdr.data_bytes != payload_bytes) {
        if (valid) {
            LabImagingDetail::set_error_buf(last_error_, "SHM payload_bytes mismatch with dims");
        }
        last_consumed_seq_ = pub_seq;
        rejected_frames_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    *ring_slot = hdr;
    completed_ring_.commit_write_slot();
    last_consumed_seq_ = pub_seq;
    frames_ingested_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

void VerasonicsUsDriver::rx_thread_loop() {
    while (running_.load(std::memory_order_acquire)) {
        const bool ok = (cfg_.backend == VerasonicsTransportBackend::POSIX_SHM_VANTAGE)
                            ? poll_posix_shm_into_ring()
                            : acquire_c_sdk_into_ring();
        if (!ok) {
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    }
}

bool VerasonicsUsDriver::poll_next_frame(SensorFrameHeader& out_frame) {
    if (!is_running()) {
        return false;
    }

    if (const SensorFrameHeader* queued = completed_ring_.peek()) {
        out_frame = *queued;
        completed_ring_.consume();
        return true;
    }

    if (!cfg_.spawn_rx_thread) {
        const bool ok = (cfg_.backend == VerasonicsTransportBackend::POSIX_SHM_VANTAGE)
                            ? poll_posix_shm_into_ring()
                            : acquire_c_sdk_into_ring();
        if (ok) {
            if (const SensorFrameHeader* queued = completed_ring_.peek()) {
                out_frame = *queued;
                completed_ring_.consume();
                return true;
            }
        }
    }
    return false;
}

bool VerasonicsUsDriver::publish_vantage_shm_volume(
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
    float confidence,
    const float* voxel_um_3,
    const float* T_sensor_to_world_16,
    const float* pose_delta_um_3,
    bool ecg_rwave_in_window)
{
    if (!is_valid_posix_shm_name(shm_name) || !voxel_data || voxel_bytes == 0U || frame_seq == 0ULL) {
        return false;
    }

    const int fd = ::shm_open(shm_name.c_str(), O_RDWR, 0666);
    if (fd < 0) {
        return false;
    }

    struct stat st{};
    if (::fstat(fd, &st) < 0 || st.st_size < static_cast<off_t>(sizeof(VantageShmControlHeader))) {
        ::close(fd);
        return false;
    }

    const size_t total_len = static_cast<size_t>(st.st_size);
    void* base = ::mmap(nullptr, total_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (base == MAP_FAILED) {
        return false;
    }

    auto* ctrl = static_cast<VantageShmControlHeader*>(base);
    if (std::memcmp(ctrl->magic, kVantageShmMagic, 8) != 0 ||
        ctrl->slot_count == 0U ||
        ctrl->slot_count > 8U ||
        voxel_bytes > ctrl->slot_capacity_bytes) {
        ::munmap(base, total_len);
        return false;
    }

    const uint32_t slot_idx = static_cast<uint32_t>((frame_seq - 1ULL) % ctrl->slot_count);
    const size_t slot_offset =
        static_cast<size_t>(ctrl->payload_region_offset) +
        static_cast<size_t>(slot_idx) * static_cast<size_t>(ctrl->slot_capacity_bytes);
    if (slot_offset > total_len || voxel_bytes > (total_len - slot_offset)) {
        ::munmap(base, total_len);
        return false;
    }

    auto& desc = ctrl->slots[slot_idx];
    const uint64_t odd_ver  = (frame_seq << 1) | 1ULL;
    const uint64_t even_ver = (frame_seq + 1ULL) << 1;

    desc.commit_version.store(odd_ver, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_release);

    std::memcpy(static_cast<uint8_t*>(base) + slot_offset, voxel_data, voxel_bytes);

    desc.frame_seq           = frame_seq;
    desc.hw_timestamp_ns     = hw_timestamp_ns;
    desc.dim_x               = dim_x;
    desc.dim_y               = dim_y;
    desc.dim_z               = dim_z;
    desc.channels            = channels;
    desc.payload_bytes       = static_cast<uint32_t>(voxel_bytes);
    desc.modality_code       = static_cast<uint8_t>(SensorModality::ULTRASOUND_3D_PA);
    desc.dtype_code          = static_cast<uint8_t>(dtype);
    desc.ecg_rwave_in_window = ecg_rwave_in_window ? 1U : 0U;
    desc.confidence          = confidence;

    if (voxel_um_3) {
        std::memcpy(desc.voxel_um, voxel_um_3, sizeof(desc.voxel_um));
    } else {
        desc.voxel_um[0] = 250.0f;
        desc.voxel_um[1] = 250.0f;
        desc.voxel_um[2] = 250.0f;
    }

    static constexpr float kIdentity16[16] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    const float* pose_src = T_sensor_to_world_16 ? T_sensor_to_world_16 : kIdentity16;
    std::memcpy(desc.T_sensor_to_world, pose_src, sizeof(desc.T_sensor_to_world));

    if (pose_delta_um_3) {
        std::memcpy(desc.pose_delta_um, pose_delta_um_3, sizeof(desc.pose_delta_um));
    } else {
        desc.pose_delta_um[0] = 0.0f;
        desc.pose_delta_um[1] = 0.0f;
        desc.pose_delta_um[2] = 0.0f;
    }

    std::atomic_thread_fence(std::memory_order_release);
    desc.commit_version.store(even_ver, std::memory_order_release);
    ctrl->published_slot_index.store(slot_idx, std::memory_order_release);
    ctrl->published_frame_seq.store(frame_seq, std::memory_order_release);

    ::munmap(base, total_len);
    return true;
}

std::shared_ptr<VerasonicsUsDriver> create_verasonics_us_from_json(const std::string& json_config) {
    JsonConfigParser p(json_config);
    VerasonicsUsConfig cfg{};

    cfg.sdk_library_path = p.get_string("sdk_library_path", cfg.sdk_library_path);
    cfg.device_uri       = p.get_string("device_uri", cfg.device_uri);
    cfg.shm_name         = p.get_string("shm_name", cfg.shm_name);

    const std::string backend_str = p.get_string("backend", "");
    if (backend_str == "posix_shm" || backend_str == "POSIX_SHM_VANTAGE" || backend_str == "shm") {
        cfg.backend = VerasonicsTransportBackend::POSIX_SHM_VANTAGE;
    } else if (backend_str == "c_sdk" || backend_str == "C_SDK_DLOPEN" || backend_str == "dlopen") {
        cfg.backend = VerasonicsTransportBackend::C_SDK_DLOPEN;
    } else if (cfg.sdk_library_path.empty() && !p.get_string("shm_name", "").empty()) {
        cfg.backend = VerasonicsTransportBackend::POSIX_SHM_VANTAGE;
    }

    cfg.shm_ring_slots        = static_cast<uint32_t>(p.get_uint("shm_ring_slots", cfg.shm_ring_slots));
    cfg.shm_slot_bytes        = static_cast<size_t>(p.get_uint("shm_slot_bytes", cfg.shm_slot_bytes));
    cfg.create_shm_if_missing = p.get_bool("create_shm_if_missing", cfg.create_shm_if_missing);
    cfg.unlink_shm_on_stop    = p.get_bool("unlink_shm_on_stop", cfg.unlink_shm_on_stop);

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
    return std::make_shared<VerasonicsUsDriver>(std::move(cfg));
}

} // namespace SurgicalCore::HAL
