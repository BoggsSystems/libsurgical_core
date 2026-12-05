#pragma once

#include "registration_types.hpp"
#include "stereo_camera_interface.hpp"
#include "segmentation_types.hpp"

#include <memory>
#include <vector>

namespace SurgicalCore::Registration {

// Stereo Camera Depth Triangulation Interface
class IStereoTriangulator {
public:
    virtual ~IStereoTriangulator() = default;

    virtual void set_calibration(const StereoCalibrationParams& params) = 0;
    [[nodiscard]] virtual StereoCalibrationParams get_calibration() const noexcept = 0;

    // Direct triangulation of a matched pixel pair
    [[nodiscard]] virtual Point3D triangulate_point(
        float u_left, float v_left, float u_right, float v_right) const = 0;

    // Full 3D point cloud reconstruction from stereo frame buffers
    virtual bool reconstruct_point_cloud(
        const uint8_t* left_img,
        const uint8_t* right_img,
        uint32_t width,
        uint32_t height,
        PointCloud3D& out_cloud) = 0;
};

// Rigid 6-DoF Transformation Solver (Horn's Quaternion / Umeyama SVD)
class IRigidMatrixSolver {
public:
    virtual ~IRigidMatrixSolver() = default;

    [[nodiscard]] virtual RigidTransform solve_rigid_transform(
        const std::vector<Point3D>& source_points,
        const std::vector<Point3D>& target_points) = 0;
};

// Biomechanical Non-Rigid Elasticity and Respiration Deformation Solver
class INonRigidDeformationSolver {
public:
    virtual ~INonRigidDeformationSolver() = default;

    virtual bool compute_deformation_field(
        const std::vector<Point3D>& ref_control_pts,
        const std::vector<Point3D>& live_control_pts,
        const BiomechanicalParams& params = BiomechanicalParams{}) = 0;

    [[nodiscard]] virtual Point3D warp_point(const Point3D& pt) const = 0;
    [[nodiscard]] virtual float get_residual_rmse_um() const noexcept = 0;
};

// Microscopic (LC-OCT um) to Macroscopic (Surgical / Galvo mm) Coordinate Transformer
class ICoordinateTransformer {
public:
    virtual ~ICoordinateTransformer() = default;

    virtual void set_micro_to_macro_rigid(const Matrix4x4f& xform) = 0;
    [[nodiscard]] virtual Matrix4x4f get_micro_to_macro_rigid() const noexcept = 0;

    // Maps a microscopic point (um) into macroscopic space (mm)
    [[nodiscard]] virtual Point3D transform_micro_to_macro(const Point3D& micro_um) const = 0;

    // Maps a macroscopic surgical point (mm) back into microscopic space (um)
    [[nodiscard]] virtual Point3D transform_macro_to_micro(const Point3D& macro_mm) const = 0;
};

// Closed-Loop 120 Hz Spatial Co-Registration and Safety Engine
class ISpatialRegistrationEngine {
public:
    virtual ~ISpatialRegistrationEngine() = default;

    // Ingests live stereo frame, triangulates tracking fiducials, and refines registration
    virtual bool update_tracking_frame(const SurgicalCore::HAL::StereoFrameView& frame) = 0;

    // Registers a localized optical biopsy volume into the surgical field
    virtual bool register_oct_volume(const Matrix4x4f& handpiece_docking_pose) = 0;

    // Direct mapping of a microscopic margin point (um) to macroscopic galvo coordinates (mm)
    [[nodiscard]] virtual Point3D map_margin_point_to_galvo(const Point3D& margin_pt_um) const = 0;

    // Transforms an entire AI 3D margin mesh into galvo laser ablation targets
    virtual bool transform_margin_mesh(
        const SurgicalCore::AI::MarginMesh& in_mesh,
        std::vector<Point3D>& out_galvo_targets_mm) = 0;

    [[nodiscard]] virtual RegistrationTelemetry get_telemetry() const noexcept = 0;
    [[nodiscard]] virtual bool is_motion_interlock_tripped() const noexcept = 0;
    virtual void reset_motion_interlock() = 0;

    // Hand-Eye Calibration (AX = XB) to align camera coordinates to surgical galvo laser frame
    virtual HandEyeCalibrationResult calibrate_hand_eye(
        const std::vector<Matrix4x4f>& camera_motions,
        const std::vector<Matrix4x4f>& laser_motions) = 0;
};

} // namespace SurgicalCore::Registration
