#pragma once

#include "safety_interface.hpp"
#include <atomic>
#include <mutex>

namespace SurgicalCore::Safety {

class MotionWatchdog : public IMotionWatchdog {
public:
    MotionWatchdog();
    ~MotionWatchdog() override = default;

    void configure_limits(const MotionLimits& limits) override;
    [[nodiscard]] MotionLimits get_limits() const noexcept override;

    void set_reference_pose(const TrackingPose& baseline) override;
    [[nodiscard]] TrackingPose get_reference_pose() const noexcept override;

    bool evaluate_pose(const TrackingPose& current_pose) override;

    [[nodiscard]] bool is_tripped() const noexcept override;
    [[nodiscard]] SafetyTripRecord get_last_trip() const noexcept override;
    void reset_watchdog() override;

    [[nodiscard]] float get_raw_displacement_mm() const noexcept override;
    [[nodiscard]] float get_compensated_offset_mm() const noexcept override;
    [[nodiscard]] float get_residual_error_mm() const noexcept override;

    void register_trip_callback(FastTripCallback cb) override;

private:
    MotionLimits limits_{};
    TrackingPose reference_pose_{};
    TrackingPose last_pose_{};
    bool has_reference_{false};

    float comp_x_mm_{0.0f};
    float comp_y_mm_{0.0f};
    float comp_z_mm_{0.0f};
    float raw_displacement_mm_{0.0f};
    float compensated_offset_mm_{0.0f};
    float residual_error_mm_{0.0f};

    std::atomic<bool> is_tripped_{false};
    SafetyTripRecord last_trip_{};

    uint32_t consecutive_low_confidence_count_{0};
    FastTripCallback trip_callback_{nullptr};
    std::mutex callback_mutex_;

    void trigger_trip(InterlockSource source, float displacement_mm, float latency_us, const char* msg);
};

} // namespace SurgicalCore::Safety
