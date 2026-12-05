#pragma once

#include "framegrabber_interface.hpp"
#include "lockfree_ring_buffer.hpp"
#include <vector>
#include <atomic>
#include <thread>
#include <chrono>

namespace SurgicalCore::HAL {

struct InternalFrameSlot {
    uint64_t frame_index{0};
    uint64_t timestamp_ns{0};
    uint32_t width{0};
    uint32_t height{0};
    uint8_t bit_depth{16};
    uint8_t phase_step_index{0};
    std::vector<uint16_t> pixels;
};

class VirtualFrameGrabber : public IFrameGrabber {
public:
    explicit VirtualFrameGrabber(size_t ring_capacity = 64);
    ~VirtualFrameGrabber() override;

    bool configure(const FrameGrabberConfig& config) override;
    bool start_acquisition() override;
    void stop_acquisition() override;
    [[nodiscard]] bool is_acquiring() const override { return acquiring_.load(std::memory_order_relaxed); }

    bool acquire_frame(RawFrameView& frame, uint32_t timeout_ms = 100) override;
    void release_frame(uint64_t frame_index) override;

    [[nodiscard]] FrameGrabberTelemetry get_telemetry() const override;

    // Producer API for injecting simulated sensor data from Phase 2 optical engine
    bool push_simulated_frame(
        uint64_t timestamp_ns,
        uint8_t phase_step,
        const uint16_t* pixels,
        size_t pixel_count
    );

    // Optional self-generating mode: starts an autonomous background thread generating synthetic test patterns
    void start_autonomous_streamer(double target_fps = 100.0);
    void stop_autonomous_streamer();

private:
    FrameGrabberConfig config_;
    std::atomic<bool> acquiring_{false};
    std::atomic<bool> configured_{false};

    // Pre-allocated ring buffer of frame slots
    LockFreeRingBuffer<InternalFrameSlot, 64> ring_buffer_;

    // Telemetry counters
    std::atomic<uint64_t> frames_acquired_{0};
    std::atomic<uint64_t> frames_dropped_{0};
    std::atomic<uint64_t> bytes_transferred_{0};
    std::chrono::steady_clock::time_point start_time_;

    // Autonomous test streaming thread
    std::atomic<bool> streamer_running_{false};
    std::thread streamer_thread_;
};

} // namespace SurgicalCore::HAL
