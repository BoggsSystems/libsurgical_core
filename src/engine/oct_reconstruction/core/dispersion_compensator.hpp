#pragma once

#include <vector>
#include <complex>
#include <cstdint>
#include <cstddef>

namespace SurgicalCore::Reconstruction {

class DispersionCompensator {
public:
    DispersionCompensator(size_t depth, float k_min, float k_max, float a2, float a3);

    [[nodiscard]] size_t depth() const noexcept { return depth_; }

    void compensate_a_scan(std::complex<float>* a_scan) const;
    void compensate_batch(std::complex<float>* b_scan, size_t batch_size) const;

    void update_coefficients(float a2, float a3);

private:
    size_t depth_;
    float k_min_;
    float k_max_;
    float a2_;
    float a3_;
    std::vector<std::complex<float>> phase_phasors_;

    void precompute_phasors();
};

} // namespace SurgicalCore::Reconstruction
