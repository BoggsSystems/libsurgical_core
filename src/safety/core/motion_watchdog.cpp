#include "motion_watchdog.hpp"
#include <cmath>
#include <cstring>
#include <chrono>

namespace SurgicalCore::Safety {

MotionWatchdog::MotionWatchdog() {
    limits_ = MotionLimits{};
}

void MotionWatchdog::configure_limits(const MotionLimits& limits) {
    limits_ = limits;
}

MotionLimits MotionWatchdog::get_limits() const noexcept {
    return limits_;
}

void MotionWatchdog::set_reference_pose(const TrackingPose& baseline) {
    reference_pose_ = baseline;
    last_pose_ = baseline;
    has_reference_ = true;
    consecutive_low_confidence_count_ = 0;
}

TrackingPose MotionWatchdog::get_reference_pose() const noexcept {
    return reference_pose_;
}

bool MotionWatchdog::evaluate_pose(const TrackingPose& current_pose) {
    if (is_tripped_.load(std::memory_order_relaxed)) {
        return false;
    }

    if (!has_reference_) {
        set_reference_pose(current_pose);
        return true;
    }

    const auto start_time = std::chrono::steady_clock::now();

    // Check confidence
    if (current_pose.confidence < limits_.min_confidence) {
        ++consecutive_low_confidence_count_;
        if (consecutive_low_confidence_count_ > limits_.max_consecutive_drops) {
            const auto end_time = std::chrono::steady_clock::now();
            const float latency_us = std::chrono::duration<float, std::micro>(end_time - start_time).count();
            trigger_trip(InterlockSource::MOTION_WATCHDOG_DISPLACEMENT, 0.0f, latency_us, "TRACKING_CONFIDENCE_LOST");
            return false;
        }
    } else {
        consecutive_low_confidence_count_ = 0;
    }

    // Displacement from reference origin
    const float dx = current_pose.x_mm - reference_pose_.x_mm;
    const float dy = current_pose.y_mm - reference_pose_.y_mm;
    const float dz = current_pose.z_mm - reference_pose_.z_mm;
    const float displacement_mm = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (displacement_mm > limits_.max_displacement_mm) {
        const auto end_time = std::chrono::steady_clock::now();
        const float latency_us = std::chrono::duration<float, std::micro>(end_time - start_time).count();
        trigger_trip(InterlockSource::MOTION_WATCHDOG_DISPLACEMENT, displacement_mm, latency_us, "DISPLACEMENT_LIMIT_EXCEEDED");
        return false;
    }

    // Velocity check if timestamps valid
    if (current_pose.timestamp_ns > last_pose_.timestamp_ns) {
        const float dt_s = static_cast<float>(current_pose.timestamp_ns - last_pose_.timestamp_ns) * 1e-9f;
        if (dt_s > 0.0f && dt_s < 0.1f) {
            const float v_dx = current_pose.x_mm - last_pose_.x_mm;
            const float v_dy = current_pose.y_mm - last_pose_.y_mm;
            const float v_dz = current_pose.z_mm - last_pose_.z_mm;
            const float velocity_mm_s = std::sqrt(v_dx * v_dx + v_dy * v_dy + v_dz * v_dz) / dt_s;

            if (velocity_mm_s > limits_.max_velocity_mm_s) {
                const auto end_time = std::chrono::steady_clock::now();
                const float latency_us = std::chrono::duration<float, std::micro>(end_time - start_time).count();
                trigger_trip(InterlockSource::MOTION_WATCHDOG_DISPLACEMENT, displacement_mm, latency_us, "EXCESSIVE_VELOCITY");
                return false;
            }
        }
    }

    last_pose_ = current_pose;
    return true;
}

bool MotionWatchdog::is_tripped() const noexcept {
    return is_tripped_.load(std::memory_order_relaxed);
}

SafetyTripRecord MotionWatchdog::get_last_trip() const noexcept {
    return last_trip_;
}

void MotionWatchdog::reset_watchdog() {
    is_tripped_.store(false, std::memory_order_relaxed);
    consecutive_low_confidence_count_ = 0;
    last_trip_ = SafetyTripRecord{};
}

void MotionWatchdog::register_trip_callback(FastTripCallback cb) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    trip_callback_ = std::move(cb);
}

void MotionWatchdog::trigger_trip(InterlockSource source, float displacement_mm, float latency_us, const char* msg) {
    is_tripped_.store(true, std::memory_order_release);

    last_trip_.timestamp_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    last_trip_.source = source;
    last_trip_.state_at_trip = SurgicalState::ACTIVE_ABLATION;
    last_trip_.displacement_mm = displacement_mm;
    last_trip_.response_latency_us = latency_us;
    if (msg) {
        std::strncpy(last_trip_.message, msg, sizeof(last_trip_.message) - 1);
    }

    FastTripCallback cb;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        cb = trip_callback_;
    }

    if (cb) {
        cb(last_trip_);
    }
}

} // namespace SurgicalCore::Safety
