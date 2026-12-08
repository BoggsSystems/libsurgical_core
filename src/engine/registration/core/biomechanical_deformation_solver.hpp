#pragma once

#include "registration_interface.hpp"

namespace SurgicalCore::Registration {

// 3D Non-Rigid Elasticity & Respiration Deformation Solver
class BiomechanicalDeformationSolver : public INonRigidDeformationSolver {
public:
    static constexpr size_t kPreallocatedControlCapacity = 64;

    BiomechanicalDeformationSolver();
    ~BiomechanicalDeformationSolver() override = default;

    bool compute_deformation_field(
        const std::vector<Point3D>& ref_control_pts,
        const std::vector<Point3D>& live_control_pts,
        const BiomechanicalParams& params = BiomechanicalParams{}) override;

    [[nodiscard]] Point3D warp_point(const Point3D& pt) const override;
    [[nodiscard]] float get_residual_rmse_um() const noexcept override;
    [[nodiscard]] size_t scratch_buffer_capacity() const noexcept { return aug_flat_.capacity(); }

private:
    std::vector<Point3D> centers_;
    std::vector<Vector3D> weights_;
    std::vector<float> aug_flat_; // Reusable flat contiguous [K x (K + 3)] augmented matrix (0 per-frame heap allocs)
    float residual_rmse_um_{0.0f};
    bool is_fitted_{false};
};

} // namespace SurgicalCore::Registration
