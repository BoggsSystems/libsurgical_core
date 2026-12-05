#pragma once

#include "stereo_camera_interface.hpp"
#include "lockfree_ring_buffer.hpp"
#include <vector>
#include <atomic>
#include <thread>
#include <chrono>

namespace SurgicalCore::HAL {

struct InternalStereoSlot {
    uint64_t frame_index{0};
    uint64_t timestamp_ns{0};
    uint32_t width{1920};
    uint32_t height{1080};
    std::vector<uint8_t> left_image;
    std::vector<uint8_t> right_image;

    float pose_x_mm{0.0f};
    float pose_y_mm{0.0f};
    float pose_z_mm{0.0f};
    float tracking_confidence{1.0f};
    bool motion_trip_detected{false};
};

class VirtualStereoCamera : public IStereoCameraStreamer {
public:
    VirtualStereoCamera();
    ~VirtualStereoCamera() override;

    bool configure(uint32_t width, uint32_t height, uint32_t fps = 120) override;
    bool start_streaming() override;
    void stop_streaming() override;
    [[nodiscard]] bool is_streaming() const override { return streaming_.load(std::memory_order_relaxed); }

    bool acquire_stereo_frame(StereoFrameView& frame, uint32_t timeout_ms = 50) override;
    void inject_motion_displacement(float dx_mm, float dy_mm, float dz_mm) override;

    // Direct single frame generator for deterministic unit testing
    void generate_single_frame(float time_sec);

private:
    uint32_t width_{1920};
    uint32_t height_{1080};
    uint32_t target_fps_{120};
    std::atomic<bool> streaming_{false};

    // Patient motion offsets
    std::atomic<float> injected_dx_{0.0f};
    std::atomic<float> injected_dy_{0.0f};
    std::atomic<float> injected_dz_{0.0f};

    uint64_t frame_sequence_{0};
    LockFreeRingBuffer<InternalStereoSlot, 16> ring_buffer_;

    std::thread stream_thread_;
    void stream_loop();
};

} // namespace SurgicalCore::HAL
