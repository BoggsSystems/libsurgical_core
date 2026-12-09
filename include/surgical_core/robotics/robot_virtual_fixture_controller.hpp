#pragma once

#include "surgical_core/hal/actuator_driver.hpp"
#include "registration_types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace SurgicalCore::Robotics {

struct DhLink {
    float a_mm{0.0f};
    float d_mm{0.0f};
    float alpha_rad{0.0f};
    float theta_offset_rad{0.0f};
    float min_q_rad{-3.14159265f};
    float max_q_rad{3.14159265f};
};

class SerialRobotModel {
public:
    explicit SerialRobotModel(std::vector<DhLink> links);

    [[nodiscard]] static SerialRobotModel make_6dof_surgical_arm();
    [[nodiscard]] static SerialRobotModel make_7dof_surgical_arm();

    [[nodiscard]] size_t dof() const noexcept { return links_.size(); }
    [[nodiscard]] const std::vector<DhLink>& links() const noexcept { return links_; }

    /// Computes homogeneous link transforms T_0^i (size = dof) and end-effector pose Matrix4x4f.
    [[nodiscard]] SurgicalCore::Registration::Matrix4x4f forward_kinematics(
        const std::vector<float>& q_rad,
        std::vector<SurgicalCore::Registration::Matrix4x4f>* out_joint_frames = nullptr) const;

    /// Computes geometric 6xN Jacobian in row-major layout (6 rows, N cols; rows 0..2 linear mm/s, rows 3..5 angular rad/s).
    [[nodiscard]] std::vector<float> compute_jacobian(const std::vector<float>& q_rad) const;

    /// Computes Yoshikawa manipulability sqrt(det(J * J^T)) for singularity proximity monitoring.
    [[nodiscard]] static float compute_manipulability(const std::vector<float>& jacobian_6xn, size_t n);

private:
    std::vector<DhLink> links_;
};

struct SdfQueryResult {
    float distance_mm{0.0f};
    SurgicalCore::Registration::Vector3D normal{0.0f, 0.0f, 1.0f};
    bool in_bounds{false};
};

/// 3D Signed-Distance Field (SDF) voxel grid with trilinear distance and gradient-normal interpolation.
class SdfGrid3D {
public:
    SdfGrid3D() = default;
    SdfGrid3D(
        uint32_t dim_x,
        uint32_t dim_y,
        uint32_t dim_z,
        float voxel_spacing_mm,
        SurgicalCore::Registration::Point3D origin_mm,
        std::vector<float> distances_mm);

    /// Helper factory constructing a spherical critical-structure obstacle (d < 0 inside, d > 0 outside).
    [[nodiscard]] static SdfGrid3D make_sphere_obstacle(
        uint32_t dim_x,
        uint32_t dim_y,
        uint32_t dim_z,
        float voxel_spacing_mm,
        SurgicalCore::Registration::Point3D origin_mm,
        SurgicalCore::Registration::Point3D obstacle_center_mm,
        float obstacle_radius_mm);

    /// Trilinearly interpolates d_SDF(p) and normalizes central-difference gradient n = grad(d_SDF)/||grad(d_SDF)||.
    [[nodiscard]] SdfQueryResult query(const SurgicalCore::Registration::Point3D& p_mm) const noexcept;

    [[nodiscard]] uint32_t dim_x() const noexcept { return dim_x_; }
    [[nodiscard]] uint32_t dim_y() const noexcept { return dim_y_; }
    [[nodiscard]] uint32_t dim_z() const noexcept { return dim_z_; }
    [[nodiscard]] bool empty() const noexcept { return data_.empty(); }

private:
    [[nodiscard]] float sample_trilinear(float x_mm, float y_mm, float z_mm, bool& in_bounds) const noexcept;

    uint32_t dim_x_{0};
    uint32_t dim_y_{0};
    uint32_t dim_z_{0};
    float voxel_spacing_mm_{1.0f};
    SurgicalCore::Registration::Point3D origin_mm_{};
    std::vector<float> data_;
};

struct VirtualFixtureConfig {
    float d_saf01_mm{1.0f};             // FPGA SAF-01 hardware trip floor (1000 um)
    float d_stop_mm{2.5f};              // Must remain strictly > d_saf01_mm
    float d_warn_mm{10.0f};             // Smoothstep attenuation onset distance (> d_stop_mm)
    float lambda_min{0.02f};            // Baseline DLS damping away from singularities
    float lambda_max{0.35f};            // Peak DLS damping at singularities
    float manipulability_threshold{0.003f}; // Singularity-adaptive damping activation threshold
    float nullspace_gain{2.0f};         // 7-DoF posture regularization gain
    float max_joint_vel_rad_s{2.5f};    // Joint velocity clamp
};

struct ControlStepResult {
    SurgicalCore::Registration::Matrix4x4f ee_pose{};
    float d_sdf_mm{10.0f};
    int32_t min_sdf_um{10000};
    SurgicalCore::Registration::Vector3D surface_normal{0.0f, 0.0f, 1.0f};
    float inward_attenuation_alpha{1.0f}; // 1.0 = unattenuated, 0.0 = inward motion stopped at d_stop
    float adaptive_lambda{0.02f};
    float manipulability{0.0f};
    std::array<float, 6> constrained_twist{}; // [vx, vy, vz (mm/s), wx, wy, wz (rad/s)]
    std::vector<float> q_dot_rad_s;
    std::vector<float> q_next_rad;
};

class RobotVirtualFixtureController {
public:
    RobotVirtualFixtureController(
        SerialRobotModel model,
        SdfGrid3D sdf_grid,
        VirtualFixtureConfig config = VirtualFixtureConfig{});

    [[nodiscard]] const SerialRobotModel& model() const noexcept { return model_; }
    [[nodiscard]] const VirtualFixtureConfig& config() const noexcept { return config_; }
    [[nodiscard]] const std::vector<float>& preferred_posture() const noexcept { return q_rest_rad_; }

    void set_preferred_posture(std::vector<float> q_rest_rad);
    void set_sdf_grid(SdfGrid3D sdf_grid);

    /// Applies anisotropic C^1 smoothstep virtual-fixture velocity constraint at end-effector position p_mm.
    [[nodiscard]] std::array<float, 6> constrain_twist(
        const SurgicalCore::Registration::Point3D& p_mm,
        const std::array<float, 6>& desired_twist,
        SdfQueryResult* out_sdf = nullptr,
        float* out_alpha = nullptr) const noexcept;

    /// Solves singularity-adaptive DLS Jacobian IK + 7-DoF null-space posture regularization.
    [[nodiscard]] std::vector<float> solve_dls_ik(
        const std::vector<float>& q_rad,
        const std::array<float, 6>& constrained_twist,
        float* out_lambda = nullptr,
        float* out_manipulability = nullptr) const;

    /// Full control step: FK -> SDF query -> anisotropic C^1 fixture -> DLS IK -> integrate dt -> optional FPGA REG_MIN_SDF_UM sync.
    [[nodiscard]] ControlStepResult step_control(
        const std::vector<float>& q_rad,
        const std::array<float, 6>& desired_twist,
        float dt_s,
        SurgicalCore::HAL::IFPGABus* fpga = nullptr) const;

private:
    SerialRobotModel model_;
    SdfGrid3D sdf_grid_;
    VirtualFixtureConfig config_;
    std::vector<float> q_rest_rad_;
};

} // namespace SurgicalCore::Robotics
