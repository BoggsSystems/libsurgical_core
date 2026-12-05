#include "dispersion_compensator.hpp"
#include <cmath>

namespace SurgicalCore::Reconstruction {

DispersionCompensator::DispersionCompensator(size_t depth, float k_min, float k_max, float a2, float a3)
    : depth_(depth), k_min_(k_min), k_max_(k_max), a2_(a2), a3_(a3) {
    precompute_phasors();
}

void DispersionCompensator::precompute_phasors() {
    phase_phasors_.resize(depth_);
    const float k0 = (k_min_ + k_max_) * 0.5f;
    const float dk = (k_max_ - k_min_) / static_cast<float>(depth_ - 1);

    for (size_t j = 0; j < depth_; ++j) {
        const float kj = k_min_ + j * dk;
        const float delta_k = kj - k0;
        // Phi(k) = a2 * delta_k^2 + a3 * delta_k^3
        const float phi = a2_ * (delta_k * delta_k) + a3_ * (delta_k * delta_k * delta_k);

        // e^(-i * phi) = cos(phi) - i * sin(phi)
        phase_phasors_[j] = std::complex<float>(std::cos(phi), -std::sin(phi));
    }
}

void DispersionCompensator::update_coefficients(float a2, float a3) {
    a2_ = a2;
    a3_ = a3;
    precompute_phasors();
}

void DispersionCompensator::compensate_a_scan(std::complex<float>* a_scan) const {
    for (size_t j = 0; j < depth_; ++j) {
        a_scan[j] *= phase_phasors_[j];
    }
}

void DispersionCompensator::compensate_batch(std::complex<float>* b_scan, size_t batch_size) const {
    #pragma omp parallel for schedule(static)
    for (size_t b = 0; b < batch_size; ++b) {
        compensate_a_scan(b_scan + b * depth_);
    }
}

} // namespace SurgicalCore::Reconstruction
