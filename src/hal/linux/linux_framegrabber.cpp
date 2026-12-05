#include "linux_framegrabber.hpp"
#include "../linux_driver/surgical_fpga_uapi.h"

#include <iostream>
#include <cstring>

#ifdef __linux__
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <poll.h>
#endif

namespace SurgicalCore::HAL {

LinuxFrameGrabber::LinuxFrameGrabber(const std::string& dev_node)
    : dev_path_(dev_node) {
#ifdef __linux__
    fd_ = open(dev_path_.c_str(), O_RDWR | O_SYNC);
    if (fd_ < 0) {
        std::cerr << "[LinuxFrameGrabber] Warning: Cannot open " << dev_path_
                  << ": " << strerror(errno) << std::endl;
        return;
    }

    void* mapped = mmap(nullptr, dma_size_, PROT_READ, MAP_SHARED, fd_, SURGICAL_DMA_MMAP_OFFSET);
    if (mapped == MAP_FAILED) {
        std::cerr << "[LinuxFrameGrabber] Error: mmap DMA ring failed: " << strerror(errno) << std::endl;
        close(fd_);
        fd_ = -1;
        return;
    }

    dma_mmap_ = mapped;
    std::cout << "[LinuxFrameGrabber] Successfully attached to " << dev_path_
              << " with 4MB DMA Ring mmap at " << mapped << std::endl;
#else
    std::cerr << "[LinuxFrameGrabber] Linux DMA driver only available on Linux." << std::endl;
#endif
}

LinuxFrameGrabber::~LinuxFrameGrabber() {
    stop_acquisition();
#ifdef __linux__
    if (dma_mmap_ && dma_mmap_ != MAP_FAILED) {
        munmap(dma_mmap_, dma_size_);
        dma_mmap_ = nullptr;
    }
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
#endif
}

bool LinuxFrameGrabber::configure(const FrameGrabberConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
    return true;
}

bool LinuxFrameGrabber::start_acquisition() {
    std::lock_guard<std::mutex> lock(mutex_);
#ifdef __linux__
    if (fd_ < 0 || !dma_mmap_) return false;
    if (ioctl(fd_, SURGICAL_IOC_DMA_START) < 0) {
        std::cerr << "[LinuxFrameGrabber] Failed to start DMA stream: " << strerror(errno) << std::endl;
        return false;
    }
    acquiring_ = true;
    frames_acquired_ = 0;
    frames_dropped_ = 0;
    start_time_ = std::chrono::steady_clock::now();
    return true;
#else
    return false;
#endif
}

void LinuxFrameGrabber::stop_acquisition() {
    std::lock_guard<std::mutex> lock(mutex_);
#ifdef __linux__
    if (fd_ >= 0 && acquiring_) {
        ioctl(fd_, SURGICAL_IOC_DMA_STOP);
        acquiring_ = false;
    }
#endif
}

bool LinuxFrameGrabber::is_acquiring() const {
    return acquiring_.load(std::memory_order_acquire);
}

bool LinuxFrameGrabber::acquire_frame(RawFrameView& frame, uint32_t timeout_ms) {
#ifdef __linux__
    if (fd_ < 0 || !dma_mmap_ || !acquiring_) return false;

    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;

    int ret = poll(&pfd, 1, static_cast<int>(timeout_ms));
    if (ret <= 0 || !(pfd.revents & POLLIN)) {
        return false;
    }

    struct surgical_dma_frame_info info{};
    if (ioctl(fd_, SURGICAL_IOC_DMA_GET_FRAME, &info) < 0) {
        return false;
    }

    // Zero-copy: Pointer points directly into kernel DMA circular ring buffer
    const char* ring_base = static_cast<const char*>(dma_mmap_);
    const uint16_t* slot_ptr = reinterpret_cast<const uint16_t*>(ring_base + (info.slot_index * SURGICAL_DMA_SLOT_SIZE));

    frame.frame_index = info.frame_index;
    frame.timestamp_ns = info.timestamp_ns;
    frame.width = info.line_count;
    frame.height = info.pixels_per_line;
    frame.bit_depth = 16;
    frame.phase_step_index = static_cast<uint8_t>(info.frame_index % 4);
    frame.data = slot_ptr;
    frame.data_size_bytes = SURGICAL_DMA_SLOT_SIZE;

    last_acquired_slot_ = info.slot_index;
    frames_acquired_++;
    frames_dropped_ = info.dropped_frames;

    return true;
#else
    (void)frame; (void)timeout_ms;
    return false;
#endif
}

void LinuxFrameGrabber::release_frame(uint64_t /*frame_index*/) {
#ifdef __linux__
    if (fd_ >= 0) {
        uint32_t slot = last_acquired_slot_;
        ioctl(fd_, SURGICAL_IOC_DMA_RELEASE_FRAME, &slot);
    }
#endif
}

FrameGrabberTelemetry LinuxFrameGrabber::get_telemetry() const {
    FrameGrabberTelemetry telem{};
    telem.frames_acquired = frames_acquired_.load(std::memory_order_relaxed);
    telem.frames_dropped = frames_dropped_.load(std::memory_order_relaxed);
    telem.is_locked = (fd_ >= 0 && dma_mmap_ != nullptr);
    telem.pcie_dma_active = acquiring_.load(std::memory_order_relaxed);
    telem.sensor_temp_c = 36.8f;

    auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start_time_).count();
    if (elapsed > 0 && telem.frames_acquired > 0) {
        // (frames * 1 MB * 8 bits) / (elapsed_sec * 1e9)
        double total_bits = static_cast<double>(telem.frames_acquired) * SURGICAL_DMA_SLOT_SIZE * 8.0;
        telem.sustained_gbps = (total_bits / static_cast<double>(elapsed)) * 1e-3;
    }
    return telem;
}

} // namespace SurgicalCore::HAL
