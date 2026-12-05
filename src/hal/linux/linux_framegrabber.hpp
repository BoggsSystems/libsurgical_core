#pragma once

#include "framegrabber_interface.hpp"
#include <string>
#include <atomic>
#include <mutex>
#include <chrono>

namespace SurgicalCore::HAL {

class LinuxFrameGrabber : public IFrameGrabber {
public:
    explicit LinuxFrameGrabber(const std::string& dev_node = "/dev/surgical_fpga0");
    ~LinuxFrameGrabber() override;

    bool is_connected() const noexcept { return fd_ >= 0 && dma_mmap_ != nullptr; }

    bool configure(const FrameGrabberConfig& config) override;
    bool start_acquisition() override;
    void stop_acquisition() override;
    bool is_acquiring() const override;

    bool acquire_frame(RawFrameView& frame, uint32_t timeout_ms = 100) override;
    void release_frame(uint64_t frame_index) override;

    FrameGrabberTelemetry get_telemetry() const override;

private:
    std::string dev_path_;
    int fd_{-1};
    void* dma_mmap_{nullptr};
    size_t dma_size_{4194304}; // 4 MB (4 slots * 1 MB)

    FrameGrabberConfig config_{};
    mutable std::mutex mutex_;
    std::atomic<bool> acquiring_{false};

    std::atomic<uint64_t> frames_acquired_{0};
    std::atomic<uint64_t> frames_dropped_{0};
    std::chrono::steady_clock::time_point start_time_{};

    // Tracks slot index held by active frames
    uint32_t last_acquired_slot_{0};
};

} // namespace SurgicalCore::HAL
