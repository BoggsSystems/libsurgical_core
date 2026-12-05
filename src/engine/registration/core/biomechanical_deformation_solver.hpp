#pragma once

#include "registration_interface.hpp"

namespace SurgicalCore::Registration {

// 3D Non-Rigid Elasticity & Respiration Deformation Solver
class BiomechanicalDeformationSolver : public INonRigidDeformationSolver {
public:
    BiomechanicalDeformationSolver() = default;
    ~BiomechanicalDeformationSolver() override = default;

    bool compute_deformation_field(
        const std::vector<Point3D>& ref_control_pts,
        const std::vector<Point3D>& live_control_pts,
        const BiomechanicalParams& params = BiomechanicalParams{}) override;

    [[nodiscard]] Point3D warp_point(const Point3D& pt) const override;
    [[nodiscard]] float get_residual_rmse_um() const noexcept override;

private:
    std::vector<Point3D> centers_;
    std::vector<Vector3D> weights_;
    float residual_rmse_um_{0.0f};
    bool is_fitted_{false};
};

} // namespace SurgicalCore::Registration
