#pragma once

#include "ablation_interface.hpp"
#include "f_theta_compensator.hpp"

namespace SurgicalCore::Ablation {

// 20 kHz FPGA Galvo Trajectory Interpolator & Jerk-Limiting Motion Planner
class GalvoTrajectoryPlanner : public IGalvoTrajectoryPlanner {
public:
    explicit GalvoTrajectoryPlanner(std::shared_ptr<IFThetaCompensator> compensator = nullptr);
    ~GalvoTrajectoryPlanner() override = default;

    bool plan_trajectory(
        const std::vector<Point3D>& targets_mm,
        const LaserParams& laser,
        std::vector<GalvoTrajectoryPoint>& out_trajectory) override;

    bool plan_pattern_trajectory(
        AblationPattern pattern,
        const std::vector<Point3D>& targets_mm,
        const LaserParams& laser,
        std::vector<GalvoTrajectoryPoint>& out_trajectory) override;

    [[nodiscard]] AblationTelemetry get_telemetry() const noexcept override;

private:
    std::shared_ptr<IFThetaCompensator> compensator_;
    AblationTelemetry telemetry_;

    const float dt_sec_{0.000050f};      // 50 us period = 20 kHz FPGA clock
    const float max_velocity_mms_{1500.0f}; // mm/s
    const float max_accel_mms2_{40000.0f};  // mm/s^2
};

} // namespace SurgicalCore::Ablation
