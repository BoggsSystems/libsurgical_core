#pragma once

#include "registration_interface.hpp"
#include "stereo_triangulator.hpp"
#include "rigid_matrix_solver.hpp"
#include "biomechanical_deformation_solver.hpp"
#include "coordinate_transformer.hpp"
#include "camera_calibrator.hpp"
#include "optical_marker_detector.hpp"
#include "hand_eye_calibrator.hpp"

#include <chrono>

namespace SurgicalCore::Registration {

// Master Closed-Loop 120 Hz Spatial Registration Engine
class SpatialRegistrationEngine : public ISpatialRegistrationEngine {
public:
    SpatialRegistrationEngine();
    ~SpatialRegistrationEngine() override = default;

    bool update_tracking_frame(const SurgicalCore::HAL::StereoFrameView& frame) override;
    bool register_oct_volume(const Matrix4x4f& handpiece_docking_pose) override;

    [[nodiscard]] Point3D map_margin_point_to_galvo(const Point3D& margin_pt_um) const override;

    bool transform_margin_mesh(
        const SurgicalCore::AI::MarginMesh& in_mesh,
        std::vector<Point3D>& out_galvo_targets_mm) override;

    [[nodiscard]] RegistrationTelemetry get_telemetry() const noexcept override;
    [[nodiscard]] bool is_motion_interlock_tripped() const noexcept override;
    void reset_motion_interlock() override;

    HandEyeCalibrationResult calibrate_hand_eye(
        const std::vector<Matrix4x4f>& camera_motions,
        const std::vector<Matrix4x4f>& laser_motions) override;

    // Sets reference fiducial constellations for tracking calibration
    void set_reference_fiducials(const std::vector<Point3D>& fiducials_mm);

    /// Explicit HIL simulation toggle for synthetic 0.20 Hz / 40 um respiratory wave injection (default: false).
    void set_synthetic_respiration_enabled(bool enabled) noexcept {
        synthetic_respiration_enabled_ = enabled;
    }
    [[nodiscard]] bool is_synthetic_respiration_enabled() const noexcept {
        return synthetic_respiration_enabled_;
    }

    /// Configures calibrated SE(3) world-to-actuator rigid transform (from HandEyeCalibrator)
    /// and transforms sensor-space target points (mm) via P_world = T_sensor_to_world * P_sensor,
    /// P_actuator = T_world_to_actuator * P_world.
    void set_world_to_actuator_transform(const Matrix4x4f& T_world_to_actuator) noexcept {
        world_to_actuator_transform_ = T_world_to_actuator;
    }
    [[nodiscard]] Matrix4x4f get_world_to_actuator_transform() const noexcept {
        return world_to_actuator_transform_;
    }
    [[nodiscard]] Point3D transform_sensor_to_actuator_se3(
        const Point3D& sensor_pt_mm,
        const Matrix4x4f& T_sensor_to_world,
        Point3D* out_world_pt_mm = nullptr) const noexcept;

    [[nodiscard]] Matrix4x4f get_live_tracking_transform() const noexcept {
        return live_rigid_tracking_transform_;
    }

private:
    StereoTriangulator triangulator_;
    RigidMatrixSolver rigid_solver_;
    BiomechanicalDeformationSolver deform_solver_;
    CoordinateTransformer coord_transformer_;
    CameraCalibrator camera_calibrator_;
    OpticalMarkerDetector marker_detector_;
    HandEyeCalibrator hand_eye_calibrator_;

    std::vector<Point3D> reference_fiducials_;
    std::vector<Point3D> current_fiducials_;
    std::vector<Point3D> detected_3d_scratch_;
    Matrix4x4f live_rigid_tracking_transform_{Matrix4x4f::identity()};
    Matrix4x4f world_to_actuator_transform_{Matrix4x4f::identity()};

    Point3D last_tracking_pose_{0.0f, 0.0f, 0.0f};
    bool is_initialized_{false};
    bool motion_trip_interlock_{false};
    bool synthetic_respiration_enabled_{false};

    RegistrationTelemetry telemetry_;
    std::chrono::high_resolution_clock::time_point last_frame_time_;
};

} // namespace SurgicalCore::Registration
