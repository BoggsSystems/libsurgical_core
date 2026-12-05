#include "sliding_window_blender.hpp"
#include <cmath>
#include <algorithm>

namespace SurgicalCore::AI {

SlidingWindowBlender::SlidingWindowBlender(const ModelConfig& config)
    : config_(config) {
    precompute_gaussian_kernel();
}

void SlidingWindowBlender::precompute_gaussian_kernel() {
    const uint32_t wx = std::max(1u, config_.window_size_x);
    const uint32_t wy = std::max(1u, config_.window_size_y);
    const uint32_t wz = std::max(1u, config_.window_size_z);

    const size_t patch_size = static_cast<size_t>(wx) * wy * wz;
    gaussian_weights_.assign(patch_size, 1.0f);

    if (!config_.enable_gaussian_blending) {
        return;
    }

    const float center_x = static_cast<float>(wx - 1) * 0.5f;
    const float center_y = static_cast<float>(wy - 1) * 0.5f;
    const float center_z = static_cast<float>(wz - 1) * 0.5f;

    const float sigma_x = std::max(1.0f, static_cast<float>(wx) * config_.gaussian_sigma);
    const float sigma_y = std::max(1.0f, static_cast<float>(wy) * config_.gaussian_sigma);
    const float sigma_z = std::max(1.0f, static_cast<float>(wz) * config_.gaussian_sigma);

    for (uint32_t z = 0; z < wz; ++z) {
        const float dz = (static_cast<float>(z) - center_z) / sigma_z;
        const float dz2 = dz * dz;
        for (uint32_t y = 0; y < wy; ++y) {
            const float dy = (static_cast<float>(y) - center_y) / sigma_y;
            const float dy2 = dy * dy;
            for (uint32_t x = 0; x < wx; ++x) {
                const float dx = (static_cast<float>(x) - center_x) / sigma_x;
                const float dx2 = dx * dx;

                const float weight = std::exp(-0.5f * (dx2 + dy2 + dz2));
                const size_t idx = (static_cast<size_t>(y) * wz + z) * wx + x;
                // Minimum floor of 1e-3 to avoid zero weights at corners
                gaussian_weights_[idx] = std::max(1e-3f, weight);
            }
        }
    }
}

void SlidingWindowBlender::initialize(
    uint32_t volume_width, uint32_t volume_height, uint32_t volume_depth, Vec3f pitch
) {
    vol_w_ = volume_width;
    vol_h_ = volume_height;
    vol_d_ = volume_depth;
    pitch_um_ = pitch;

    const size_t total = static_cast<size_t>(vol_w_) * vol_h_ * vol_d_;
    prob_accumulator_.assign(total, 0.0f);
    weight_accumulator_.assign(total, 0.0f);
    dominant_class_.assign(total, TissueClass::NORMAL_TISSUE);
}

std::vector<PatchOrigin> SlidingWindowBlender::calculate_patch_origins() const {
    std::vector<PatchOrigin> origins;
    if (vol_w_ == 0 || vol_h_ == 0 || vol_d_ == 0) return origins;

    const uint32_t wx = config_.window_size_x;
    const uint32_t wy = config_.window_size_y;
    const uint32_t wz = config_.window_size_z;

    const uint32_t sx = std::max(1u, config_.stride_x);
    const uint32_t sy = std::max(1u, config_.stride_y);
    const uint32_t sz = std::max(1u, config_.stride_z);

    auto compute_axis_steps = [](uint32_t vol_len, uint32_t win_len, uint32_t stride) {
        std::vector<uint32_t> steps;
        if (vol_len <= win_len) {
            steps.push_back(0);
            return steps;
        }
        for (uint32_t s = 0; s + win_len <= vol_len; s += stride) {
            steps.push_back(s);
        }
        // Ensure coverage to edge of volume
        if (steps.back() + win_len < vol_len) {
            steps.push_back(vol_len - win_len);
        }
        return steps;
    };

    const auto x_steps = compute_axis_steps(vol_w_, wx, sx);
    const auto y_steps = compute_axis_steps(vol_h_, wy, sy);
    const auto z_steps = compute_axis_steps(vol_d_, wz, sz);

    origins.reserve(x_steps.size() * y_steps.size() * z_steps.size());
    for (uint32_t y : y_steps) {
        for (uint32_t z : z_steps) {
            for (uint32_t x : x_steps) {
                origins.push_back({x, y, z});
            }
        }
    }

    return origins;
}

void SlidingWindowBlender::accumulate_patch(
    uint32_t origin_x, uint32_t origin_y, uint32_t origin_z,
    const float* patch_probs,
    const TissueClass* patch_classes
) {
    const uint32_t wx = config_.window_size_x;
    const uint32_t wy = config_.window_size_y;
    const uint32_t wz = config_.window_size_z;

    for (uint32_t py = 0; py < wy; ++py) {
        const uint32_t vy = origin_y + py;
        if (vy >= vol_h_) continue;

        for (uint32_t pz = 0; pz < wz; ++pz) {
            const uint32_t vz = origin_z + pz;
            if (vz >= vol_d_) continue;

            for (uint32_t px = 0; px < wx; ++px) {
                const uint32_t vx = origin_x + px;
                if (vx >= vol_w_) continue;

                const size_t patch_idx = (static_cast<size_t>(py) * wz + pz) * wx + px;
                const size_t vol_idx = (static_cast<size_t>(vy) * vol_d_ + vz) * vol_w_ + vx;

                const float weight = config_.enable_gaussian_blending ? gaussian_weights_[patch_idx] : 1.0f;
                const float prob = patch_probs[patch_idx];
                const auto cls = patch_classes ? patch_classes[patch_idx] : TissueClass::NORMAL_TISSUE;

                prob_accumulator_[vol_idx] += prob * weight;
                weight_accumulator_[vol_idx] += weight;

                // If patch detects malignant tissue with higher weight or confidence, update dominant class
                if (is_malignant(cls) && prob >= config_.probability_threshold) {
                    dominant_class_[vol_idx] = cls;
                }
            }
        }
    }
}

bool SlidingWindowBlender::finalize(VoxelProbabilityMap& out_map) const {
    if (vol_w_ == 0 || vol_h_ == 0 || vol_d_ == 0) return false;

    out_map = VoxelProbabilityMap(vol_w_, vol_h_, vol_d_, pitch_um_);
    const size_t total = static_cast<size_t>(vol_w_) * vol_h_ * vol_d_;

    for (size_t i = 0; i < total; ++i) {
        const float w = weight_accumulator_[i];
        float normalized_prob = 0.0f;
        if (w > 1e-6f) {
            normalized_prob = std::clamp(prob_accumulator_[i] / w, 0.0f, 1.0f);
        }

        // Map linear index back to (x, y, z)
        const uint32_t x = static_cast<uint32_t>(i % vol_w_);
        const size_t rem = i / vol_w_;
        const uint32_t z = static_cast<uint32_t>(rem % vol_d_);
        const uint32_t y = static_cast<uint32_t>(rem / vol_d_);

        auto cls = dominant_class_[i];
        if (normalized_prob < config_.probability_threshold) {
            cls = TissueClass::NORMAL_TISSUE;
        }

        out_map.set_voxel(x, y, z, normalized_prob, cls);
    }

    return true;
}

} // namespace SurgicalCore::AI
