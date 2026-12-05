#pragma once

#include "ablation_types.hpp"
#include "svo_volume.hpp"
#include "segmentation_interface.hpp"
#include "registration_interface.hpp"

#include <memory>
#include <vector>

namespace SurgicalCore::HAL {
    class IFPGABus;
}

namespace SurgicalCore::Ablation {

// F-Theta Lens Distortion and XY2-100 DAC Word Compensator
class IFThetaCompensator {
public:
    virtual ~IFThetaCompensator() = default;

    virtual void set_parameters(const FThetaDistortionParams& params) = 0;
    [[nodiscard]] virtual FThetaDistortionParams get_parameters() const noexcept = 0;

    // Maps macroscopic target (mm) to 16-bit signed XY2-100 galvo counts
    virtual bool forward_compensate(
        float x_mm, float y_mm,
        int16_t& galvo_x_counts, int16_t& galvo_y_counts) const = 0;

    // Maps 16-bit signed XY2-100 galvo counts back to undistorted physical position (mm)
    virtual bool inverse_compensate(
        int16_t galvo_x_counts, int16_t galvo_y_counts,
        float& x_mm, float& y_mm) const = 0;
};

enum class AblationPattern : uint8_t {
    SPIRAL_ARCHIMEDEAN = 0,
    BIDIRECTIONAL_RASTER = 1,
    PERIMETER_CONTOUR = 2
};

// 20 kHz FPGA Galvo Trajectory Interpolator & Jerk-Limiting Motion Planner
class IGalvoTrajectoryPlanner {
public:
    virtual ~IGalvoTrajectoryPlanner() = default;

    // Plans 20 kHz (50 us) motion trajectory across target ablation points
    virtual bool plan_trajectory(
        const std::vector<Point3D>& targets_mm,
        const LaserParams& laser,
        std::vector<GalvoTrajectoryPoint>& out_trajectory) = 0;

    virtual bool plan_pattern_trajectory(
        AblationPattern pattern,
        const std::vector<Point3D>& targets_mm,
        const LaserParams& laser,
        std::vector<GalvoTrajectoryPoint>& out_trajectory) {
        (void)pattern;
        return plan_trajectory(targets_mm, laser, out_trajectory);
    }

    [[nodiscard]] virtual AblationTelemetry get_telemetry() const noexcept = 0;
};

// Cold Femtosecond Laser Tissue Photodisruption Physics Simulator
class IFemtosecondAblationSimulator {
public:
    virtual ~IFemtosecondAblationSimulator() = default;

    // Simulates non-thermal plasma optical breakdown vaporizing tissue voxels from SVO
    virtual bool execute_ablation(
        const std::vector<GalvoTrajectoryPoint>& trajectory,
        const LaserParams& laser,
        SurgicalCore::Reconstruction::SVOVolume& volume,
        AblationCrater& out_crater) = 0;
};

// Closed-Loop Surgical Controller (Sense -> Classify -> Act -> Verify)
class IClosedLoopSurgicalController {
public:
    virtual ~IClosedLoopSurgicalController() = default;

    virtual void set_fpga_bus(std::shared_ptr<SurgicalCore::HAL::IFPGABus> bus) { (void)bus; }
    virtual std::shared_ptr<SurgicalCore::HAL::IFPGABus> get_fpga_bus() const { return nullptr; }

    // Executes a complete autonomous or surgeon-supervised Mohs stage
    virtual ClosedLoopVerification execute_resection_stage(
        SurgicalCore::Reconstruction::SVOVolume& volume,
        uint32_t stage_index = 1) = 0;
};

} // namespace SurgicalCore::Ablation
