#include "virtual_stereo_camera.hpp"
#include <cmath>
#include <numbers>

namespace SurgicalCore::HAL {

VirtualStereoCamera::VirtualStereoCamera() {
    configure(1920, 1080, 120);
}

VirtualStereoCamera::~VirtualStereoCamera() {
    stop_streaming();
}

bool VirtualStereoCamera::configure(uint32_t width, uint32_t height, uint32_t fps) {
    if (streaming_.load(std::memory_order_relaxed)) {
        return false;
    }
    width_ = width;
    height_ = height;
    target_fps_ = fps;

    // Pre-allocate slots in ring buffer
    for (size_t i = 0; i < ring_buffer_.capacity(); ++i) {
        auto* slot = ring_buffer_.claim_write_slot();
        if (slot) {
            slot->width = width_;
            slot->height = height_;
            slot->left_image.resize(static_cast<size_t>(width_) * height_, 128);
            slot->right_image.resize(static_cast<size_t>(width_) * height_, 128);
            ring_buffer_.commit_write_slot();
        }
    }
    ring_buffer_.reset();
    return true;
}

bool VirtualStereoCamera::start_streaming() {
    if (streaming_.load(std::memory_order_relaxed)) return true;

    streaming_.store(true, std::memory_order_release);
    stream_thread_ = std::thread(&VirtualStereoCamera::stream_loop, this);
    return true;
}

void VirtualStereoCamera::stop_streaming() {
    if (streaming_.load(std::memory_order_relaxed)) {
        streaming_.store(false, std::memory_order_release);
        if (stream_thread_.joinable()) {
            stream_thread_.join();
        }
    }
}

void VirtualStereoCamera::inject_motion_displacement(float dx_mm, float dy_mm, float dz_mm) {
    injected_dx_.store(dx_mm, std::memory_order_release);
    injected_dy_.store(dy_mm, std::memory_order_release);
    injected_dz_.store(dz_mm, std::memory_order_release);
}

void VirtualStereoCamera::generate_single_frame(float time_sec) {
    auto* slot = ring_buffer_.claim_write_slot();
    if (!slot) return;

    slot->frame_index = frame_sequence_++;
    slot->timestamp_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );

    // Physiological chest/facial breathing motion (0.2 Hz cycle)
    const float breath_x = 0.08f * std::sin(2.0f * std::numbers::pi_v<float> * 0.2f * time_sec);
    const float breath_y = 0.05f * std::cos(2.0f * std::numbers::pi_v<float> * 0.2f * time_sec);
    const float breath_z = 0.12f * std::sin(2.0f * std::numbers::pi_v<float> * 0.2f * time_sec);

    // Sum physiological baseline with external sudden displacements
    slot->pose_x_mm = breath_x + injected_dx_.load(std::memory_order_acquire);
    slot->pose_y_mm = breath_y + injected_dy_.load(std::memory_order_acquire);
    slot->pose_z_mm = breath_z + injected_dz_.load(std::memory_order_acquire);

    // Calculate displacement magnitude from nominal
    const float total_disp_mm = std::sqrt(
        slot->pose_x_mm * slot->pose_x_mm +
        slot->pose_y_mm * slot->pose_y_mm +
        slot->pose_z_mm * slot->pose_z_mm
    );

    // Motion threshold: > 0.1 mm triggers emergency trip flag
    slot->motion_trip_detected = (total_disp_mm > 0.10f);
    slot->tracking_confidence = (total_disp_mm > 0.50f) ? 0.3f : 0.98f;

    // Render realistic 4-fiducial constellation into left and right image rasters
    if (!slot->left_image.empty() && !slot->right_image.empty()) {
        std::fill(slot->left_image.begin(), slot->left_image.end(), static_cast<uint8_t>(25));
        std::fill(slot->right_image.begin(), slot->right_image.end(), static_cast<uint8_t>(25));

        const float f_px = 1200.0f;
        const float cx = static_cast<float>(width_) * 0.5f;
        const float cy = static_cast<float>(height_) * 0.5f;
        const float baseline = 40.0f;

        const float pts_x[4] = {-10.0f,  10.0f,  10.0f, -10.0f};
        const float pts_y[4] = {-10.0f, -10.0f,  10.0f,  10.0f};

        for (int i = 0; i < 4; ++i) {
            const float X = pts_x[i] + slot->pose_x_mm;
            const float Y = pts_y[i] + slot->pose_y_mm;
            const float Z = 150.0f + slot->pose_z_mm;

            const float u_L = f_px * (X / Z) + cx;
            const float v_L = f_px * (Y / Z) + cy;

            const float u_R = f_px * ((X - baseline) / Z) + cx;
            const float v_R = f_px * (Y / Z) + cy;

            for (int dy = -5; dy <= 5; ++dy) {
                for (int dx = -5; dx <= 5; ++dx) {
                    if (dx * dx + dy * dy <= 25) {
                        const int lx = static_cast<int>(std::round(u_L)) + dx;
                        const int ly = static_cast<int>(std::round(v_L)) + dy;
                        if (lx >= 0 && lx < static_cast<int>(width_) && ly >= 0 && ly < static_cast<int>(height_)) {
                            slot->left_image[ly * width_ + lx] = 245;
                        }

                        const int rx = static_cast<int>(std::round(u_R)) + dx;
                        const int ry = static_cast<int>(std::round(v_R)) + dy;
                        if (rx >= 0 && rx < static_cast<int>(width_) && ry >= 0 && ry < static_cast<int>(height_)) {
                            slot->right_image[ry * width_ + rx] = 245;
                        }
                    }
                }
            }
        }
    }

    ring_buffer_.commit_write_slot();
}

bool VirtualStereoCamera::acquire_stereo_frame(StereoFrameView& frame, uint32_t timeout_ms) {
    const auto start_wait = std::chrono::steady_clock::now();
    const auto timeout_duration = std::chrono::milliseconds(timeout_ms);

    while (true) {
        const auto* slot = ring_buffer_.peek();
        if (slot) {
            frame.frame_index = slot->frame_index;
            frame.timestamp_ns = slot->timestamp_ns;
            frame.width = slot->width;
            frame.height = slot->height;
            frame.channels = 1;
            frame.left_image = slot->left_image.data();
            frame.right_image = slot->right_image.data();
            frame.image_bytes = slot->left_image.size();

            frame.pose_x_mm = slot->pose_x_mm;
            frame.pose_y_mm = slot->pose_y_mm;
            frame.pose_z_mm = slot->pose_z_mm;
            frame.quat_x = 0.0f;
            frame.quat_y = 0.0f;
            frame.quat_z = 0.0f;
            frame.quat_w = 1.0f;
            frame.tracking_confidence = slot->tracking_confidence;
            frame.motion_trip_detected = slot->motion_trip_detected;

            ring_buffer_.consume();
            return true;
        }

        if (std::chrono::steady_clock::now() - start_wait >= timeout_duration) {
            break;
        }
        std::this_thread::yield();
    }
    return false;
}

void VirtualStereoCamera::stream_loop() {
    const auto period = std::chrono::duration<double>(1.0 / target_fps_);
    const auto start_time = std::chrono::steady_clock::now();

    while (streaming_.load(std::memory_order_relaxed)) {
        const auto now = std::chrono::steady_clock::now();
        const float time_sec = static_cast<float>(
            std::chrono::duration<double>(now - start_time).count()
        );

        generate_single_frame(time_sec);

        const auto next_frame = now + std::chrono::duration_cast<std::chrono::nanoseconds>(period);
        std::this_thread::sleep_until(next_frame);
    }
}

} // namespace SurgicalCore::HAL
