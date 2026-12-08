#include "biomechanical_deformation_solver.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Registration {

BiomechanicalDeformationSolver::BiomechanicalDeformationSolver() {
    centers_.reserve(kPreallocatedControlCapacity);
    weights_.reserve(kPreallocatedControlCapacity);
    aug_flat_.reserve(kPreallocatedControlCapacity * (kPreallocatedControlCapacity + 3U));
}

bool BiomechanicalDeformationSolver::compute_deformation_field(
    const std::vector<Point3D>& ref_control_pts,
    const std::vector<Point3D>& live_control_pts,
    const BiomechanicalParams& params) {
    if (ref_control_pts.size() != live_control_pts.size() || ref_control_pts.empty()) {
        is_fitted_ = false;
        return false;
    }

    const size_t K = ref_control_pts.size();
    const size_t cols = K + 3U;

    centers_.resize(K);
    std::copy(ref_control_pts.begin(), ref_control_pts.end(), centers_.begin());

    weights_.resize(K);
    for (size_t i = 0; i < K; ++i) {
        weights_[i] = Vector3D{0.0f, 0.0f, 0.0f};
    }

    // Reuse contiguous flat augmented matrix [Phi + lambda * I | dx | dy | dz] without per-frame heap allocations
    aug_flat_.resize(K * cols);

    constexpr float sigma = 10.0f; // mm
    constexpr float inv_two_sigma_sq = 1.0f / (2.0f * sigma * sigma);

    for (size_t i = 0; i < K; ++i) {
        float* row = aug_flat_.data() + i * cols;
        for (size_t j = 0; j < K; ++j) {
            const float dist = ref_control_pts[i].distance_to(ref_control_pts[j]);
            row[j] = std::exp(-dist * dist * inv_two_sigma_sq);
        }
        row[i] += params.regularizer_lambda;
        row[K]      = live_control_pts[i].x - ref_control_pts[i].x;
        row[K + 1U] = live_control_pts[i].y - ref_control_pts[i].y;
        row[K + 2U] = live_control_pts[i].z - ref_control_pts[i].z;
    }

    // Solve A * W = B in-place on flat contiguous buffer using Gauss-Jordan elimination with partial pivoting
    for (size_t col = 0; col < K; ++col) {
        size_t max_row = col;
        float max_val = std::abs(aug_flat_[col * cols + col]);
        for (size_t r = col + 1U; r < K; ++r) {
            const float cand = std::abs(aug_flat_[r * cols + col]);
            if (cand > max_val) {
                max_val = cand;
                max_row = r;
            }
        }

        if (max_val < 1e-7f) {
            is_fitted_ = false;
            return false;
        }

        if (max_row != col) {
            float* r_col = aug_flat_.data() + col * cols;
            float* r_max = aug_flat_.data() + max_row * cols;
            std::swap_ranges(r_col + col, r_col + cols, r_max + col);
        }

        float* pivot_row = aug_flat_.data() + col * cols;
        const float inv_pivot = 1.0f / pivot_row[col];
        for (size_t c = col; c < cols; ++c) {
            pivot_row[c] *= inv_pivot;
        }

        for (size_t r = 0; r < K; ++r) {
            if (r != col) {
                float* target_row = aug_flat_.data() + r * cols;
                const float factor = target_row[col];
                for (size_t c = col; c < cols; ++c) {
                    target_row[c] -= factor * pivot_row[c];
                }
            }
        }
    }

    for (size_t i = 0; i < K; ++i) {
        const float* row = aug_flat_.data() + i * cols;
        weights_[i].x = row[K];
        weights_[i].y = row[K + 1U];
        weights_[i].z = row[K + 2U];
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
