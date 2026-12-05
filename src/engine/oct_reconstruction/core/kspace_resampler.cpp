#include "kspace_resampler.hpp"
#include <cmath>
#include <numbers>
#include <algorithm>

namespace SurgicalCore::Reconstruction {

KSpaceResampler::KSpaceResampler(size_t depth, float center_wavelength_nm, float bandwidth_nm)
    : depth_(depth) {
    precompute_lookup_tables(center_wavelength_nm, bandwidth_nm);
}

void KSpaceResampler::precompute_lookup_tables(float center_nm, float bandwidth_nm) {
    const float l_min_um = (center_nm - bandwidth_nm * 0.5f) * 1e-3f;
    const float l_max_um = (center_nm + bandwidth_nm * 0.5f) * 1e-3f;

    // k = 2*pi / lambda
    k_min_ = (2.0f * std::numbers::pi_v<float>) / l_max_um;
    k_max_ = (2.0f * std::numbers::pi_v<float>) / l_min_um;

    low_indices_.resize(depth_);
    fractional_weights_.resize(depth_);

    // Compute raw non-uniform k coordinates
    std::vector<float> raw_k(depth_);
    const float dl = (l_max_um - l_min_um) / static_cast<float>(depth_ - 1);
    for (size_t i = 0; i < depth_; ++i) {
        const float l = l_min_um + i * dl;
        raw_k[i] = (2.0f * std::numbers::pi_v<float>) / l;
    }

    // raw_k is descending, so reverse or search appropriately
    const float dk_uniform = (k_max_ - k_min_) / static_cast<float>(depth_ - 1);

    for (size_t j = 0; j < depth_; ++j) {
        const float target_k = k_min_ + j * dk_uniform;

        // Find bracket in raw_k (which goes from k_max at index 0 down to k_min at index depth_-1)
        size_t idx = 0;
        for (size_t i = 0; i < depth_ - 1; ++i) {
            if (target_k >= raw_k[i + 1] && target_k <= raw_k[i]) {
                idx = i;
                break;
            }
        }
        if (target_k < raw_k[depth_ - 1]) idx = depth_ - 2;

        low_indices_[j] = idx;
        const float span = raw_k[idx] - raw_k[idx + 1];
        if (std::abs(span) > 1e-9f) {
            fractional_weights_[j] = (raw_k[idx] - target_k) / span;
        } else {
            fractional_weights_[j] = 0.0f;
        }
    }
}

void KSpaceResampler::resample_a_scan(const float* raw_spectrum, float* out_resampled) const {
    for (size_t j = 0; j < depth_; ++j) {
        const size_t i = low_indices_[j];
        const float w = fractional_weights_[j];
        // Linear interpolation between raw_k[i] and raw_k[i+1]
        out_resampled[j] = raw_spectrum[i] * (1.0f - w) + raw_spectrum[i + 1] * w;
    }
}

void KSpaceResampler::resample_batch(const float* raw_b_scan, float* out_resampled, size_t batch_size) const {
    #pragma omp parallel for schedule(static)
    for (size_t b = 0; b < batch_size; ++b) {
        resample_a_scan(raw_b_scan + b * depth_, out_resampled + b * depth_);
    }
}

} // namespace SurgicalCore::Reconstruction
