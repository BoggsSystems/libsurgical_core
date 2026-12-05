#include "f_theta_compensator.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Ablation {

FThetaCompensator::FThetaCompensator(FThetaDistortionParams params)
    : params_(params) {}

void FThetaCompensator::set_parameters(const FThetaDistortionParams& params) {
    params_ = params;
}

FThetaDistortionParams FThetaCompensator::get_parameters() const noexcept {
    return params_;
}

bool FThetaCompensator::forward_compensate(
    float x_mm, float y_mm,
    int16_t& galvo_x_counts, int16_t& galvo_y_counts) const {
    const float half_field = params_.field_size_mm * 0.5f;

    // Boundary check
    if (std::abs(x_mm) > half_field * 1.2f || std::abs(y_mm) > half_field * 1.2f) {
        return false;
    }

    float r_sq = x_mm * x_mm + y_mm * y_mm;
    float eta = 1.0f + params_.k1 * r_sq + params_.k2 * r_sq * r_sq;

    float x_dist = x_mm * eta;
    float y_dist = y_mm * eta;

    // Map to 16-bit signed XY2-100 full scale
    float scale = static_cast<float>(params_.max_dac_counts) / half_field;
    int32_t cx = static_cast<int32_t>(std::round(x_dist * scale));
    int32_t cy = static_cast<int32_t>(std::round(y_dist * scale));

    galvo_x_counts = static_cast<int16_t>(std::clamp(cx, -32768, 32767));
    galvo_y_counts = static_cast<int16_t>(std::clamp(cy, -32768, 32767));

    return true;
}

bool FThetaCompensator::inverse_compensate(
    int16_t galvo_x_counts, int16_t galvo_y_counts,
    float& x_mm, float& y_mm) const {
    const float half_field = params_.field_size_mm * 0.5f;
    float scale = half_field / static_cast<float>(params_.max_dac_counts);

    float x_dist = static_cast<float>(galvo_x_counts) * scale;
    float y_dist = static_cast<float>(galvo_y_counts) * scale;

    float r_dist = std::sqrt(x_dist * x_dist + y_dist * y_dist);
    if (r_dist < 1e-6f) {
        x_mm = 0.0f;
        y_mm = 0.0f;
        return true;
    }

    // Solve for undistorted radius r via 4 Newton-Raphson iterations:
    // f(r) = r * (1 + k1*r^2 + k2*r^4) - r_dist = 0
    float r = r_dist;
    for (int iter = 0; iter < 4; ++iter) {
        float r_sq = r * r;
        float f = r * (1.0f + params_.k1 * r_sq + params_.k2 * r_sq * r_sq) - r_dist;
        float df = 1.0f + 3.0f * params_.k1 * r_sq + 5.0f * params_.k2 * r_sq * r_sq;
        if (std::abs(df) < 1e-6f) break;
        r -= f / df;
    }

    float eta = 1.0f + params_.k1 * r * r + params_.k2 * r * r * r * r;
    x_mm = x_dist / eta;
    y_mm = y_dist / eta;

    return true;
}

} // namespace SurgicalCore::Ablation
