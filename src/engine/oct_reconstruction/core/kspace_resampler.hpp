#pragma once

#include <vector>
#include <cstdint>
#include <cstddef>

namespace SurgicalCore::Reconstruction {

class KSpaceResampler {
public:
    KSpaceResampler(size_t depth, float center_wavelength_nm, float bandwidth_nm);

    [[nodiscard]] size_t depth() const noexcept { return depth_; }

    void resample_a_scan(const float* raw_spectrum, float* out_resampled) const;
    void resample_batch(const float* raw_b_scan, float* out_resampled, size_t batch_size) const;

    [[nodiscard]] float k_min() const noexcept { return k_min_; }
    [[nodiscard]] float k_max() const noexcept { return k_max_; }

private:
    size_t depth_;
    float k_min_{0.0f};
    float k_max_{0.0f};

    // Precomputed interpolation lookups
    std::vector<size_t> low_indices_;
    std::vector<float> fractional_weights_;

    void precompute_lookup_tables(float center_nm, float bandwidth_nm);
};

} // namespace SurgicalCore::Reconstruction
