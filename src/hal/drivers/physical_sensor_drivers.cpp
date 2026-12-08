#include "physical_sensor_drivers.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#endif

namespace SurgicalCore::HAL {

namespace {

uint64_t monotonic_steady_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

size_t align_up_64(size_t v) noexcept {
    return (v + 63U) & ~static_cast<size_t>(63U);
}

int open_nonblocking_udp_socket(
    const std::string& bind_ipv4,
    uint16_t bind_port,
    int desired_rcvbuf_bytes,
    uint16_t& out_bound_port)
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return -1;
    }

    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ::close(fd);
        return -1;
    }

    int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    // Configure high-throughput receive socket buffer with graceful OS-cap fallback
    for (int rcv = std::max(desired_rcvbuf_bytes, 65536); rcv >= 65536; rcv /= 2) {
        if (::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof(rcv)) == 0) {
            break;
        }
    }

    // Enable kernel receive timestamping (SCM_TIMESTAMPNS on Linux, SCM_TIMESTAMP on POSIX/macOS)
    int ts_on = 1;
#ifdef SO_TIMESTAMPNS
    if (::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &ts_on, sizeof(ts_on)) != 0)
#endif
    {
#ifdef SO_TIMESTAMP
        (void)::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMP, &ts_on, sizeof(ts_on));
#endif
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(bind_port);
    if (bind_ipv4.empty() || bind_ipv4 == "0.0.0.0") {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (::inet_pton(AF_INET, bind_ipv4.c_str(), &addr.sin_addr) != 1) {
        ::close(fd);
        return -1;
    }

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;
    }

    sockaddr_in actual{};
    socklen_t actual_len = sizeof(actual);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&actual), &actual_len) == 0) {
        out_bound_port = ntohs(actual.sin_port);
    } else {
        out_bound_port = bind_port;
    }
    return fd;
}

ssize_t recv_udp_with_kernel_ts(int fd, void* buf, size_t max_len, uint64_t& out_kernel_ts_ns) noexcept {
    iovec iov{};
    iov.iov_base = buf;
    iov.iov_len  = max_len;

    alignas(8) char ctrl_buf[128]{};
    msghdr msg{};
    msg.msg_iov        = &iov;
    msg.msg_iovlen     = 1;
    msg.msg_control    = ctrl_buf;
    msg.msg_controllen = sizeof(ctrl_buf);

    const ssize_t n = ::recvmsg(fd, &msg, MSG_DONTWAIT);
    if (n <= 0) {
        return n;
    }

    out_kernel_ts_ns = 0;
    for (cmsghdr* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
#ifdef SCM_TIMESTAMPNS
        if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_TIMESTAMPNS &&
            cmsg->cmsg_len >= CMSG_LEN(sizeof(timespec))) {
            timespec ts{};
            std::memcpy(&ts, CMSG_DATA(cmsg), sizeof(ts));
            out_kernel_ts_ns = static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL +
                               static_cast<uint64_t>(ts.tv_nsec);
            break;
        }
#endif
#ifdef SCM_TIMESTAMP
        if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_TIMESTAMP &&
            cmsg->cmsg_len >= CMSG_LEN(sizeof(timeval))) {
            timeval tv{};
            std::memcpy(&tv, CMSG_DATA(cmsg), sizeof(tv));
            out_kernel_ts_ns = static_cast<uint64_t>(tv.tv_sec) * 1'000'000'000ULL +
                               static_cast<uint64_t>(tv.tv_usec) * 1'000ULL;
            break;
        }
#endif
    }

    if (out_kernel_ts_ns == 0) {
        out_kernel_ts_ns = monotonic_steady_ns();
    }
    return n;
}

} // namespace

// ============================================================================
// 1. Udp10GbeSensorDriver Implementation
// ============================================================================

Udp10GbeSensorDriver::Udp10GbeSensorDriver(Udp10GbeDriverConfig cfg)
    : cfg_(std::move(cfg)), rx_scratch_(65536U, 0U) {}

Udp10GbeSensorDriver::~Udp10GbeSensorDriver() {
    stop();
}

std::string Udp10GbeSensorDriver::driver_name() const {
    return (cfg_.modality == SensorModality::ULTRASOUND_3D_PA)
               ? "Physical_10GbE_UDP_3D_Ultrasound_Driver"
               : "Physical_10GbE_UDP_OCT_Volumetric_Driver";
}

bool Udp10GbeSensorDriver::start() {
    if (is_running()) {
        return true;
    }

    const size_t slab_bytes = std::max<size_t>(cfg_.max_frame_bytes, 4096U);
    for (auto& slab : payload_slabs_) {
        slab.assign(slab_bytes, 0U);
    }
    for (auto& ctx : reassembly_) {
        ctx = ReassemblyContext{};
    }
    completed_ring_.reset();

    uint16_t port = 0;
    sock_fd_ = open_nonblocking_udp_socket(cfg_.bind_ipv4, cfg_.bind_port, cfg_.so_rcvbuf_bytes, port);
    if (sock_fd_ < 0) {
        return false;
    }

    bound_port_.store(port, std::memory_order_release);
    running_.store(true, std::memory_order_release);

    if (cfg_.spawn_rx_thread) {
        rx_thread_ = std::thread(&Udp10GbeSensorDriver::rx_thread_loop, this);
    }
    return true;
}

void Udp10GbeSensorDriver::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    bound_port_.store(0, std::memory_order_release);
    (void)was_running;
}

void Udp10GbeSensorDriver::rx_thread_loop() {
    while (running_.load(std::memory_order_acquire)) {
        if (drain_socket_nonblocking() == 0U) {
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
    }
}

uint32_t Udp10GbeSensorDriver::drain_socket_nonblocking() {
    if (sock_fd_ < 0 || !is_running()) {
        return 0;
    }

    uint32_t count = 0;
    for (uint32_t iter = 0; iter < 4096U; ++iter) {
        uint64_t kernel_ts_ns = 0;
        const ssize_t n = recv_udp_with_kernel_ts(
            sock_fd_, rx_scratch_.data(), rx_scratch_.size(), kernel_ts_ns
        );
        if (n <= 0) {
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                break;
            }
            break;
        }
        packets_received_.fetch_add(1, std::memory_order_relaxed);
        process_datagram(rx_scratch_.data(), static_cast<size_t>(n), kernel_ts_ns);
        ++count;
    }
    return count;
}

void Udp10GbeSensorDriver::process_datagram(
    const uint8_t* buf,
    size_t len,
    uint64_t kernel_rx_ns)
{
    if (len < sizeof(Udp10GbePacketHeader)) {
        dropped_packets_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    Udp10GbePacketHeader wire{};
    std::memcpy(&wire, buf, sizeof(wire));

    if (wire.magic[0] != 'S' || wire.magic[1] != 'C' ||
        wire.magic[2] != '1' || wire.magic[3] != '0') {
        dropped_packets_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    const size_t avail_payload = len - sizeof(Udp10GbePacketHeader);
    if (wire.total_frags == 0U ||
        wire.total_frags > kMaxFragmentsPerFrame ||
        wire.frag_idx >= wire.total_frags ||
        wire.frag_payload_bytes > avail_payload ||
        wire.total_frame_bytes == 0U ||
        wire.total_frame_bytes > payload_slabs_[0].size() ||
        static_cast<uint64_t>(wire.frag_offset_bytes) + wire.frag_payload_bytes > wire.total_frame_bytes) {
        dropped_packets_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    // Locate existing reassembly context for frame_seq or recycle oldest context
    ReassemblyContext* ctx = nullptr;
    size_t victim_idx = 0;
    uint64_t oldest_seq = UINT64_MAX;

    for (size_t i = 0; i < kReassemblySlots; ++i) {
        if (reassembly_[i].active && reassembly_[i].frame_seq == wire.frame_seq) {
            ctx = &reassembly_[i];
            break;
        }
        if (!reassembly_[i].active) {
            victim_idx = i;
            oldest_seq = 0;
        } else if (reassembly_[i].frame_seq < oldest_seq) {
            oldest_seq = reassembly_[i].frame_seq;
            victim_idx = i;
        }
    }

    if (!ctx) {
        ctx = &reassembly_[victim_idx];
        *ctx = ReassemblyContext{};
        ctx->active            = true;
        ctx->frame_seq         = wire.frame_seq;
        ctx->total_frags       = wire.total_frags;
        ctx->total_frame_bytes = wire.total_frame_bytes;
        ctx->slab_idx          = next_slab_cursor_;
        next_slab_cursor_      = (next_slab_cursor_ + 1U) % static_cast<uint32_t>(kSlabPoolSize);
        ctx->first_hdr         = wire;
    } else if (ctx->total_frags != wire.total_frags ||
               ctx->total_frame_bytes != wire.total_frame_bytes) {
        dropped_packets_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    const size_t word_idx = wire.frag_idx >> 6;
    const uint64_t bit_mask = 1ULL << (wire.frag_idx & 63U);
    if ((ctx->frag_bitmap[word_idx] & bit_mask) != 0ULL) {
        // Duplicate UDP fragment ignored idempotently
        return;
    }

    ctx->frag_bitmap[word_idx] |= bit_mask;
    ctx->received_frags++;
    ctx->accumulated_bytes += wire.frag_payload_bytes;
    ctx->latest_rx_ns = kernel_rx_ns;
    if (wire.hw_timestamp_ns != 0ULL) {
        ctx->hw_timestamp_ns = wire.hw_timestamp_ns;
    }
    if (wire.frag_idx == 0U) {
        ctx->first_hdr = wire;
    }

    std::memcpy(payload_slabs_[ctx->slab_idx].data() + wire.frag_offset_bytes,
                buf + sizeof(Udp10GbePacketHeader),
                wire.frag_payload_bytes);

    if (ctx->received_frags == ctx->total_frags &&
        ctx->accumulated_bytes == ctx->total_frame_bytes) {
        SensorFramePacket pkt{};
        pkt.kernel_rx_timestamp_ns = ctx->latest_rx_ns;
        pkt.slab_index             = ctx->slab_idx;
        pkt.reassembled_fragments  = ctx->received_frags;

        const auto& fh = ctx->first_hdr;
        pkt.header.hw_timestamp_ns     = (ctx->hw_timestamp_ns != 0ULL) ? ctx->hw_timestamp_ns : monotonic_steady_ns();
        pkt.header.frame_seq           = ctx->frame_seq;
        pkt.header.modality            = (fh.modality_code <= static_cast<uint8_t>(SensorModality::FORCE_BIO_TELEMETRY))
                                             ? static_cast<SensorModality>(fh.modality_code)
                                             : cfg_.modality;
        pkt.header.dtype_code          = fh.dtype_code;
        pkt.header.ecg_rwave_in_window = (fh.flags & 0x01U) != 0U;
        for (int d = 0; d < 4; ++d) {
            pkt.header.dims[d] = fh.dims[d];
        }
        for (int v = 0; v < 3; ++v) {
            pkt.header.voxel_um[v] = fh.voxel_um[v];
        }
        pkt.header.confidence         = std::clamp(fh.confidence, 0.0f, 1.0f);
        pkt.header.zero_copy_data_ptr = payload_slabs_[ctx->slab_idx].data();
        pkt.header.data_bytes         = ctx->total_frame_bytes;

        auto* slot = completed_ring_.claim_write_slot();
        if (!slot) {
            completed_ring_.consume();
            slot = completed_ring_.claim_write_slot();
        }
        if (slot) {
            *slot = pkt;
            completed_ring_.commit_write_slot();
        }

        frames_reassembled_.fetch_add(1, std::memory_order_relaxed);
        ctx->active = false;
    }
}

bool Udp10GbeSensorDriver::poll_next_packet(SensorFramePacket& out_packet) {
    if (!is_running()) {
        return false;
    }
    if (!cfg_.spawn_rx_thread) {
        (void)drain_socket_nonblocking();
    }
    const auto* ptr = completed_ring_.peek();
    if (!ptr) {
        return false;
    }
    out_packet = *ptr;
    completed_ring_.consume();
    return true;
}

bool Udp10GbeSensorDriver::poll_next_frame(SensorFrameHeader& out_frame) {
    SensorFramePacket pkt{};
    if (!poll_next_packet(pkt)) {
        return false;
    }
    out_frame = pkt.header;
    return true;
}

// ============================================================================
// 2. ShmOrV4l2GmslCameraDriver Implementation (POSIX shm_open/mmap + Linux V4L2)
// ============================================================================

ShmOrV4l2GmslCameraDriver::ShmOrV4l2GmslCameraDriver(GmslCameraDriverConfig cfg)
    : cfg_(std::move(cfg)) {}

ShmOrV4l2GmslCameraDriver::~ShmOrV4l2GmslCameraDriver() {
    stop();
}

std::string ShmOrV4l2GmslCameraDriver::driver_name() const {
    if (cfg_.backend == GmslTransportBackend::LINUX_V4L2_MMAP) {
        return "Physical_GMSL2_V4L2_Mmap_Camera_Driver";
    }
    return (cfg_.modality == SensorModality::FLUORESCENCE_HYPER)
               ? "Physical_GMSL2_PosixSHM_NIR_Fluorescence_Driver"
               : "Physical_GMSL2_PosixSHM_4K_Endoscope_Driver";
}

bool ShmOrV4l2GmslCameraDriver::start() {
    if (is_running()) {
        return true;
    }
    if (cfg_.backend == GmslTransportBackend::LINUX_V4L2_MMAP) {
        return start_linux_v4l2();
    }
    return start_posix_shm();
}

void ShmOrV4l2GmslCameraDriver::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel) && shm_fd_ < 0 && v4l2_fd_ < 0) {
        return;
    }
    if (cfg_.backend == GmslTransportBackend::LINUX_V4L2_MMAP) {
        stop_linux_v4l2();
    } else {
        stop_posix_shm();
    }
}

bool ShmOrV4l2GmslCameraDriver::start_posix_shm() {
    if (cfg_.shm_name.empty() || cfg_.shm_name[0] != '/') {
        return false;
    }

    const uint32_t slots = std::clamp<uint32_t>(cfg_.shm_ring_slots, 1U, 8U);
    const size_t default_frame_bytes =
        static_cast<size_t>(cfg_.width) * static_cast<size_t>(cfg_.height) * std::max<size_t>(1U, cfg_.channels);
    const size_t slot_bytes = align_up_64(cfg_.shm_slot_bytes > 0 ? cfg_.shm_slot_bytes : default_frame_bytes);
    const size_t hdr_bytes  = align_up_64(sizeof(GmslShmControlHeader));
    const size_t total_bytes = hdr_bytes + static_cast<size_t>(slots) * slot_bytes;

    const int open_flags = cfg_.create_shm_if_missing ? (O_CREAT | O_RDWR) : O_RDWR;
    shm_fd_ = ::shm_open(cfg_.shm_name.c_str(), open_flags, 0666);
    if (shm_fd_ < 0) {
        return false;
    }

    struct stat st{};
    if (::fstat(shm_fd_, &st) < 0) {
        ::close(shm_fd_);
        shm_fd_ = -1;
        return false;
    }

    bool newly_created = false;
    if (st.st_size == 0) {
        if (::ftruncate(shm_fd_, static_cast<off_t>(total_bytes)) < 0) {
            ::close(shm_fd_);
            shm_fd_ = -1;
            if (cfg_.unlink_shm_on_stop) {
                (void)::shm_unlink(cfg_.shm_name.c_str());
            }
            return false;
        }
        newly_created   = true;
        shm_total_bytes_ = total_bytes;
    } else {
        shm_total_bytes_ = static_cast<size_t>(st.st_size);
        if (shm_total_bytes_ < hdr_bytes + 64U) {
            ::close(shm_fd_);
            shm_fd_ = -1;
            return false;
        }
    }

    void* mapped = ::mmap(nullptr, shm_total_bytes_, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
    if (mapped == MAP_FAILED) {
        ::close(shm_fd_);
        shm_fd_ = -1;
        return false;
    }

    shm_base_ = mapped;
    auto* ctrl = static_cast<GmslShmControlHeader*>(shm_base_);
    if (newly_created || std::memcmp(ctrl->magic, "SCGMSL02", 8) != 0) {
        std::memset(shm_base_, 0, hdr_bytes);
        std::memcpy(ctrl->magic, "SCGMSL02", 8);
        ctrl->slot_count            = slots;
        ctrl->slot_capacity_bytes   = static_cast<uint32_t>(slot_bytes);
        ctrl->payload_region_offset = hdr_bytes;
        ctrl->published_frame_seq.store(0, std::memory_order_release);
        ctrl->published_slot_index.store(0, std::memory_order_release);
    }

    last_consumed_seq_ = 0;
    running_.store(true, std::memory_order_release);
    return true;
}

void ShmOrV4l2GmslCameraDriver::stop_posix_shm() {
    if (shm_base_ && shm_base_ != MAP_FAILED) {
        ::munmap(shm_base_, shm_total_bytes_);
    }
    shm_base_        = nullptr;
    shm_total_bytes_ = 0;
    if (shm_fd_ >= 0) {
        ::close(shm_fd_);
        shm_fd_ = -1;
    }
    if (cfg_.unlink_shm_on_stop && !cfg_.shm_name.empty()) {
        (void)::shm_unlink(cfg_.shm_name.c_str());
    }
}

bool ShmOrV4l2GmslCameraDriver::poll_posix_shm(SensorFrameHeader& out_frame) {
    if (!shm_base_) {
        return false;
    }

    const auto* ctrl = static_cast<const GmslShmControlHeader*>(shm_base_);
    const uint64_t pub_seq = ctrl->published_frame_seq.load(std::memory_order_acquire);
    if (pub_seq == 0ULL || pub_seq <= last_consumed_seq_) {
        return false;
    }

    const uint32_t slot_idx = ctrl->published_slot_index.load(std::memory_order_acquire);
    if (slot_idx >= ctrl->slot_count || slot_idx >= 8U) {
        return false;
    }

    const auto& desc = ctrl->slots[slot_idx];
    const uint64_t v1 = desc.commit_version.load(std::memory_order_acquire);
    if ((v1 & 1ULL) != 0ULL) {
        return false; // Producer mid-write
    }

    const size_t slot_offset =
        static_cast<size_t>(ctrl->payload_region_offset) +
        static_cast<size_t>(slot_idx) * static_cast<size_t>(ctrl->slot_capacity_bytes);
    if (slot_offset + desc.payload_bytes > shm_total_bytes_) {
        return false;
    }

    SensorFrameHeader hdr{};
    hdr.hw_timestamp_ns     = (desc.hw_timestamp_ns != 0ULL) ? desc.hw_timestamp_ns : monotonic_steady_ns();
    hdr.frame_seq           = desc.frame_seq;
    hdr.modality            = static_cast<SensorModality>(desc.modality_code);
    hdr.dtype_code          = desc.dtype_code;
    hdr.ecg_rwave_in_window = true;
    hdr.dims[0]             = desc.width;
    hdr.dims[1]             = desc.height;
    hdr.dims[2]             = 1U;
    hdr.dims[3]             = desc.channels;
    for (int i = 0; i < 3; ++i) {
        hdr.voxel_um[i]      = desc.pixel_pitch_um[i];
        hdr.pose_delta_um[i] = desc.pose_delta_um[i];
    }
    for (int i = 0; i < 16; ++i) {
        hdr.T_sensor_to_world[i] = desc.T_cam_to_world[i];
    }
    hdr.confidence         = desc.confidence;
    hdr.zero_copy_data_ptr = static_cast<const uint8_t*>(shm_base_) + slot_offset;
    hdr.data_bytes         = desc.payload_bytes;

    std::atomic_thread_fence(std::memory_order_acquire);
    const uint64_t v2 = desc.commit_version.load(std::memory_order_acquire);
    if (v1 != v2) {
        return false;
    }

    last_consumed_seq_ = pub_seq;
    out_frame          = hdr;
    frames_ingested_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

bool ShmOrV4l2GmslCameraDriver::publish_frame_to_posix_shm(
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
    float confidence,
    const float* T_cam_to_world_16,
    const float* pose_delta_um_3)
{
    if (shm_name.empty() || !pixel_data || pixel_bytes == 0U || frame_seq == 0ULL) {
        return false;
    }

    const int fd = ::shm_open(shm_name.c_str(), O_RDWR, 0666);
    if (fd < 0) {
        return false;
    }

    struct stat st{};
    if (::fstat(fd, &st) < 0 || st.st_size < static_cast<off_t>(sizeof(GmslShmControlHeader))) {
        ::close(fd);
        return false;
    }

    const size_t total_len = static_cast<size_t>(st.st_size);
    void* base = ::mmap(nullptr, total_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (base == MAP_FAILED) {
        return false;
    }

    auto* ctrl = static_cast<GmslShmControlHeader*>(base);
    if (std::memcmp(ctrl->magic, "SCGMSL02", 8) != 0 ||
        ctrl->slot_count == 0U ||
        pixel_bytes > ctrl->slot_capacity_bytes) {
        ::munmap(base, total_len);
        return false;
    }

    const uint32_t slot_idx = static_cast<uint32_t>((frame_seq - 1ULL) % ctrl->slot_count);
    const size_t slot_offset =
        static_cast<size_t>(ctrl->payload_region_offset) +
        static_cast<size_t>(slot_idx) * static_cast<size_t>(ctrl->slot_capacity_bytes);
    if (slot_offset + pixel_bytes > total_len) {
        ::munmap(base, total_len);
        return false;
    }

    auto& desc = ctrl->slots[slot_idx];
    const uint64_t odd_ver  = (frame_seq << 1) | 1ULL;
    const uint64_t even_ver = (frame_seq + 1ULL) << 1;

    desc.commit_version.store(odd_ver, std::memory_order_release);
    std::memcpy(static_cast<uint8_t*>(base) + slot_offset, pixel_data, pixel_bytes);

    desc.frame_seq       = frame_seq;
    desc.hw_timestamp_ns = hw_timestamp_ns;
    desc.width           = width;
    desc.height          = height;
    desc.channels        = channels;
    desc.payload_bytes   = static_cast<uint32_t>(pixel_bytes);
    desc.modality_code   = static_cast<uint8_t>(modality);
    desc.dtype_code      = static_cast<uint8_t>(dtype);
    desc.pixel_pitch_um[0] = 4.5f;
    desc.pixel_pitch_um[1] = 4.5f;
    desc.pixel_pitch_um[2] = 100.0f;
    desc.confidence        = std::clamp(confidence, 0.0f, 1.0f);

    static constexpr float kIdentity16[16] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    const float* pose_src = T_cam_to_world_16 ? T_cam_to_world_16 : kIdentity16;
    std::memcpy(desc.T_cam_to_world, pose_src, sizeof(desc.T_cam_to_world));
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

bool ShmOrV4l2GmslCameraDriver::start_linux_v4l2() {
#ifdef __linux__
    v4l2_fd_ = ::open(cfg_.v4l2_device_path.c_str(), O_RDWR | O_NONBLOCK);
    if (v4l2_fd_ < 0) {
        return false;
    }

    v4l2_capability cap{};
    if (::ioctl(v4l2_fd_, VIDIOC_QUERYCAP, &cap) < 0 ||
        ((cap.capabilities & V4L2_CAP_VIDEO_CAPTURE) == 0U) ||
        ((cap.capabilities & V4L2_CAP_STREAMING) == 0U)) {
        ::close(v4l2_fd_);
        v4l2_fd_ = -1;
        return false;
    }

    v4l2_format fmt{};
    fmt.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width       = cfg_.width;
    fmt.fmt.pix.height      = cfg_.height;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field       = V4L2_FIELD_NONE;
    (void)::ioctl(v4l2_fd_, VIDIOC_S_FMT, &fmt);

    v4l2_requestbuffers req{};
    req.count  = std::clamp<uint32_t>(cfg_.shm_ring_slots, 2U, 8U);
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(v4l2_fd_, VIDIOC_REQBUFS, &req) < 0 || req.count < 1U) {
        ::close(v4l2_fd_);
        v4l2_fd_ = -1;
        return false;
    }

    v4l2_buffers_.resize(req.count);
    for (uint32_t i = 0; i < req.count; ++i) {
        v4l2_buffer buf{};
        buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index  = i;
        if (::ioctl(v4l2_fd_, VIDIOC_QUERYBUF, &buf) < 0) {
            stop_linux_v4l2();
            return false;
        }
        void* p = ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, v4l2_fd_, buf.m.offset);
        if (p == MAP_FAILED) {
            stop_linux_v4l2();
            return false;
        }
        v4l2_buffers_[i] = V4l2MappedBuffer{p, buf.length};
        if (::ioctl(v4l2_fd_, VIDIOC_QBUF, &buf) < 0) {
            stop_linux_v4l2();
            return false;
        }
    }

    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (::ioctl(v4l2_fd_, VIDIOC_STREAMON, &type) < 0) {
        stop_linux_v4l2();
        return false;
    }

    v4l2_held_buf_idx_ = -1;
    v4l2_frame_seq_    = 0;
    running_.store(true, std::memory_order_release);
    return true;
#else
    return false;
#endif
}

void ShmOrV4l2GmslCameraDriver::stop_linux_v4l2() {
#ifdef __linux__
    if (v4l2_fd_ >= 0) {
        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        (void)::ioctl(v4l2_fd_, VIDIOC_STREAMOFF, &type);
    }
    for (auto& b : v4l2_buffers_) {
        if (b.ptr && b.ptr != MAP_FAILED) {
            ::munmap(b.ptr, b.length);
        }
    }
    v4l2_buffers_.clear();
    v4l2_held_buf_idx_ = -1;
    if (v4l2_fd_ >= 0) {
        ::close(v4l2_fd_);
        v4l2_fd_ = -1;
    }
#endif
}

bool ShmOrV4l2GmslCameraDriver::poll_linux_v4l2(SensorFrameHeader& out_frame) {
#ifdef __linux__
    if (v4l2_fd_ < 0) {
        return false;
    }

    if (v4l2_held_buf_idx_ >= 0) {
        v4l2_buffer rel{};
        rel.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        rel.memory = V4L2_MEMORY_MMAP;
        rel.index  = static_cast<uint32_t>(v4l2_held_buf_idx_);
        (void)::ioctl(v4l2_fd_, VIDIOC_QBUF, &rel);
        v4l2_held_buf_idx_ = -1;
    }

    v4l2_buffer dq{};
    dq.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    dq.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(v4l2_fd_, VIDIOC_DQBUF, &dq) < 0) {
        return false;
    }

    if (dq.index >= v4l2_buffers_.size()) {
        return false;
    }

    v4l2_held_buf_idx_ = static_cast<int>(dq.index);
    ++v4l2_frame_seq_;

    out_frame                     = SensorFrameHeader{};
    out_frame.hw_timestamp_ns     = monotonic_steady_ns();
    out_frame.frame_seq           = v4l2_frame_seq_;
    out_frame.modality            = cfg_.modality;
    out_frame.dtype_code          = static_cast<uint8_t>(SensorDType::UINT8);
    out_frame.dims[0]             = cfg_.width;
    out_frame.dims[1]             = cfg_.height;
    out_frame.dims[2]             = 1U;
    out_frame.dims[3]             = cfg_.channels;
    out_frame.confidence          = 0.99f;
    out_frame.zero_copy_data_ptr  = v4l2_buffers_[dq.index].ptr;
    out_frame.data_bytes          = (dq.bytesused > 0U) ? dq.bytesused : v4l2_buffers_[dq.index].length;

    frames_ingested_.fetch_add(1, std::memory_order_relaxed);
    return true;
#else
    (void)out_frame;
    return false;
#endif
}

bool ShmOrV4l2GmslCameraDriver::poll_next_frame(SensorFrameHeader& out_frame) {
    if (!is_running()) {
        return false;
    }
    if (cfg_.backend == GmslTransportBackend::LINUX_V4L2_MMAP) {
        return poll_linux_v4l2(out_frame);
    }
    return poll_posix_shm(out_frame);
}

// ============================================================================
// 3. UdpTrackerForceBioDriver Implementation
// ============================================================================

UdpTrackerForceBioDriver::UdpTrackerForceBioDriver(UdpTrackerForceBioConfig cfg)
    : cfg_(std::move(cfg))
{
    for (auto& w : latest_wrench_) {
        w.store(0.0f, std::memory_order_relaxed);
    }
}

UdpTrackerForceBioDriver::~UdpTrackerForceBioDriver() {
    stop();
}

std::string UdpTrackerForceBioDriver::driver_name() const {
    return (cfg_.modality == SensorModality::OPTICAL_TRACKER_6D)
               ? "Physical_UDP_OpticalTracker6D_SE3_Driver"
               : "Physical_UDP_ForceTorque6D_ECG_Bio_Driver";
}

bool UdpTrackerForceBioDriver::start() {
    if (is_running()) {
        return true;
    }
    telemetry_ring_.reset();

    uint16_t port = 0;
    sock_fd_ = open_nonblocking_udp_socket(cfg_.bind_ipv4, cfg_.bind_port, cfg_.so_rcvbuf_bytes, port);
    if (sock_fd_ < 0) {
        return false;
    }

    bound_port_.store(port, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    return true;
}

void UdpTrackerForceBioDriver::stop() {
    running_.store(false, std::memory_order_release);
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    bound_port_.store(0, std::memory_order_release);
}

uint32_t UdpTrackerForceBioDriver::drain_socket_nonblocking() {
    if (sock_fd_ < 0 || !is_running()) {
        return 0;
    }

    uint32_t count = 0;
    alignas(8) uint8_t buf[512]{};

    for (uint32_t iter = 0; iter < 1024U; ++iter) {
        uint64_t kernel_ts_ns = 0;
        const ssize_t n = recv_udp_with_kernel_ts(sock_fd_, buf, sizeof(buf), kernel_ts_ns);
        if (n <= 0) {
            break;
        }
        if (static_cast<size_t>(n) < sizeof(UdpTrackerForceBioPacket)) {
            continue;
        }

        UdpTrackerForceBioPacket wire{};
        std::memcpy(&wire, buf, sizeof(wire));
        if (wire.magic[0] != 'S' || wire.magic[1] != 'C' ||
            wire.magic[2] != 'T' || wire.magic[3] != 'B') {
            continue;
        }

        SensorFrameHeader hdr{};
        hdr.hw_timestamp_ns     = (wire.hw_timestamp_ns != 0ULL) ? wire.hw_timestamp_ns : monotonic_steady_ns();
        hdr.frame_seq           = wire.frame_seq;
        hdr.modality            = (wire.modality_code <= static_cast<uint8_t>(SensorModality::FORCE_BIO_TELEMETRY))
                                      ? static_cast<SensorModality>(wire.modality_code)
                                      : cfg_.modality;
        hdr.dtype_code          = static_cast<uint8_t>(SensorDType::FLOAT32);
        hdr.ecg_rwave_in_window = (wire.ecg_rwave_in_window != 0U);

        if ((wire.valid_mask & 0x01U) != 0U) {
            std::memcpy(hdr.T_sensor_to_world, wire.T_sensor_to_world, sizeof(hdr.T_sensor_to_world));
            std::memcpy(hdr.pose_delta_um, wire.pose_delta_um, sizeof(hdr.pose_delta_um));
        }
        if ((wire.valid_mask & 0x02U) != 0U) {
            for (size_t k = 0; k < 6; ++k) {
                latest_wrench_[k].store(wire.wrench_6d[k], std::memory_order_release);
            }
            const float fx = wire.wrench_6d[0];
            const float fy = wire.wrench_6d[1];
            const float fz = wire.wrench_6d[2];
            hdr.force_newtons = std::sqrt(fx * fx + fy * fy + fz * fz);
        }
        hdr.confidence         = std::clamp(wire.confidence, 0.0f, 1.0f);
        hdr.zero_copy_data_ptr = nullptr;
        hdr.data_bytes         = 0;

        auto* slot = telemetry_ring_.claim_write_slot();
        if (!slot) {
            telemetry_ring_.consume();
            slot = telemetry_ring_.claim_write_slot();
        }
        if (slot) {
            *slot = hdr;
            telemetry_ring_.commit_write_slot();
        }

        packets_received_.fetch_add(1, std::memory_order_relaxed);
        ++count;
        (void)kernel_ts_ns;
    }
    return count;
}

bool UdpTrackerForceBioDriver::poll_next_frame(SensorFrameHeader& out_frame) {
    if (!is_running()) {
        return false;
    }
    (void)drain_socket_nonblocking();
    const auto* ptr = telemetry_ring_.peek();
    if (!ptr) {
        return false;
    }
    out_frame = *ptr;
    telemetry_ring_.consume();
    return true;
}

std::array<float, 6> UdpTrackerForceBioDriver::latest_wrench_6d() const noexcept {
    std::array<float, 6> out{};
    for (size_t k = 0; k < 6; ++k) {
        out[k] = latest_wrench_[k].load(std::memory_order_acquire);
    }
    return out;
}

} // namespace SurgicalCore::HAL
