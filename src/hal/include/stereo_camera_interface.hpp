#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace SurgicalCore::HAL {

struct StereoFrameView {
    uint64_t frame_index{0};
    uint64_t timestamp_ns{0};
    uint32_t width{1920};
    uint32_t height{1080};
    uint32_t channels{1}; // 1 = 8-bit mono, 3 = RGB24

    const uint8_t* left_image{nullptr};
    const uint8_t* right_image{nullptr};
    size_t image_bytes{0};

    // Tracking pose output (6-DoF relative to wound bed origin)
    float pose_x_mm{0.0f};
    float pose_y_mm{0.0f};
    float pose_z_mm{0.0f};
    float quat_x{0.0f};
    float quat_y{0.0f};
    float quat_z{0.0f};
    float quat_w{1.0f};

    float tracking_confidence{1.0f}; // 0.0 to 1.0
    bool motion_trip_detected{false};
};

class IStereoCameraStreamer {
public:
    virtual ~IStereoCameraStreamer() = default;

    virtual bool configure(uint32_t width, uint32_t height, uint32_t fps = 120) = 0;
    virtual bool start_streaming() = 0;
    virtual void stop_streaming() = 0;
    virtual bool is_streaming() const = 0;

    virtual bool acquire_stereo_frame(StereoFrameView& frame, uint32_t timeout_ms = 50) = 0;
    virtual void inject_motion_displacement(float dx_mm, float dy_mm, float dz_mm) = 0;
};

} // namespace SurgicalCore::HAL
