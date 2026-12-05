#pragma once

#include "registration_interface.hpp"

namespace SurgicalCore::Registration {

// Solves 6-DoF rigid spatial transformation [R | t] minimizing least-squares point distance
class RigidMatrixSolver : public IRigidMatrixSolver {
public:
    RigidMatrixSolver() = default;
    ~RigidMatrixSolver() override = default;

    [[nodiscard]] RigidTransform solve_rigid_transform(
        const std::vector<Point3D>& source_points,
        const std::vector<Point3D>& target_points) override;

private:
    // 3x3 SVD / Eigen-decomposition helper
    static void compute_svd_3x3(const float H[3][3], float U[3][3], float S[3], float V[3][3]);
};

} // namespace SurgicalCore::Registration
