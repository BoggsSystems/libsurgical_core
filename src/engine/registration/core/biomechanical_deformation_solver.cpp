#include "biomechanical_deformation_solver.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Registration {

bool BiomechanicalDeformationSolver::compute_deformation_field(
    const std::vector<Point3D>& ref_control_pts,
    const std::vector<Point3D>& live_control_pts,
    const BiomechanicalParams& params) {
    if (ref_control_pts.size() != live_control_pts.size() || ref_control_pts.empty()) {
        is_fitted_ = false;
        return false;
    }

    const size_t K = ref_control_pts.size();
    centers_ = ref_control_pts;
    weights_.assign(K, Vector3D{0.0f, 0.0f, 0.0f});

    // Gaussian RBF kernel parameter
    float sigma = 10.0f; // mm
    float inv_two_sigma_sq = 1.0f / (2.0f * sigma * sigma);

    // Build K x K Gram matrix Phi + lambda * I
    std::vector<std::vector<float>> A(K, std::vector<float>(K, 0.0f));
    for (size_t i = 0; i < K; ++i) {
        for (size_t j = 0; j < K; ++j) {
            float dist = ref_control_pts[i].distance_to(ref_control_pts[j]);
            A[i][j] = std::exp(-dist * dist * inv_two_sigma_sq);
        }
        A[i][i] += params.regularizer_lambda;
    }

    // Right hand side: displacements Dx, Dy, Dz
    std::vector<float> bx(K), by(K), bz(K);
    for (size_t i = 0; i < K; ++i) {
        bx[i] = live_control_pts[i].x - ref_control_pts[i].x;
        by[i] = live_control_pts[i].y - ref_control_pts[i].y;
        bz[i] = live_control_pts[i].z - ref_control_pts[i].z;
    }

    // Solve A * W = B using Gauss-Jordan elimination with partial pivoting
    // Augmented matrix [A | bx | by | bz]
    std::vector<std::vector<float>> aug(K, std::vector<float>(K + 3, 0.0f));
    for (size_t i = 0; i < K; ++i) {
        for (size_t j = 0; j < K; ++j) {
            aug[i][j] = A[i][j];
        }
        aug[i][K] = bx[i];
        aug[i][K + 1] = by[i];
        aug[i][K + 2] = bz[i];
    }

    for (size_t col = 0; col < K; ++col) {
        // Find pivot
        size_t max_row = col;
        float max_val = std::abs(aug[col][col]);
        for (size_t r = col + 1; r < K; ++r) {
            if (std::abs(aug[r][col]) > max_val) {
                max_val = std::abs(aug[r][col]);
                max_row = r;
            }
        }

        if (max_val < 1e-7f) {
            is_fitted_ = false;
            return false;
        }

        std::swap(aug[col], aug[max_row]);

        float pivot = aug[col][col];
        for (size_t c = col; c < K + 3; ++c) {
            aug[col][c] /= pivot;
        }

        for (size_t r = 0; r < K; ++r) {
            if (r != col) {
                float factor = aug[r][col];
                for (size_t c = col; c < K + 3; ++c) {
                    aug[r][c] -= factor * aug[col][c];
                }
            }
        }
    }

    for (size_t i = 0; i < K; ++i) {
        weights_[i].x = aug[i][K];
        weights_[i].y = aug[i][K + 1];
        weights_[i].z = aug[i][K + 2];
    }

    is_fitted_ = true;

    // Compute residual RMSE
    float sum_sq_err = 0.0f;
    for (size_t i = 0; i < K; ++i) {
        Point3D warped = warp_point(ref_control_pts[i]);
        float d = warped.distance_to(live_control_pts[i]);
        sum_sq_err += d * d;
    }
    residual_rmse_um_ = std::sqrt(sum_sq_err / static_cast<float>(K)) * 1000.0f;

    return true;
}

Point3D BiomechanicalDeformationSolver::warp_point(const Point3D& pt) const {
    if (!is_fitted_ || centers_.empty()) {
        return pt;
    }

    float sigma = 10.0f;
    float inv_two_sigma_sq = 1.0f / (2.0f * sigma * sigma);

    Vector3D disp{0.0f, 0.0f, 0.0f};
    for (size_t k = 0; k < centers_.size(); ++k) {
        float dist = pt.distance_to(centers_[k]);
        float basis = std::exp(-dist * dist * inv_two_sigma_sq);
        disp.x += weights_[k].x * basis;
        disp.y += weights_[k].y * basis;
        disp.z += weights_[k].z * basis;
    }

    return pt + disp;
}

float BiomechanicalDeformationSolver::get_residual_rmse_um() const noexcept {
    return residual_rmse_um_;
}

} // namespace SurgicalCore::Registration
