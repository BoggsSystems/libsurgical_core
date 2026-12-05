#include "noise_model.hpp"
#include <cmath>
#include <algorithm>

namespace SurgicalCore::Simulation {

void RealisticDetectorNoise::apply_noise(RawInterferogram& frame) {
    if (frame.pixel_data.empty()) return;

    // Normal distribution for CMOS readout noise
    std::normal_distribution<float> readout_dist(0.0f, readout_noise_std_);
    // Exponential distribution for Rayleigh speckle intensity modulation
    std::exponential_distribution<float> speckle_dist(1.0f);

    for (size_t i = 0; i < frame.pixel_data.size(); ++i) {
        float val = static_cast<float>(frame.pixel_data[i]);

        // 1. Rayleigh speckle modulation: I_speckle = I * (1 + contrast * (X - 1))
        const float speckle_mult = 1.0f + speckle_contrast_ * (speckle_dist(rng_) - 1.0f);
        val *= std::max(0.0f, speckle_mult);

        // 2. Poisson shot noise approximation (Gaussian with sigma = sqrt(val))
        if (val > 1.0f) {
            std::normal_distribution<float> shot_dist(0.0f, std::sqrt(val * 0.1f));
            val += shot_dist(rng_);
        }

        // 3. Additive CMOS readout noise
        val += readout_dist(rng_);

        frame.pixel_data[i] = static_cast<uint16_t>(std::clamp(val, 0.0f, 65535.0f));
    }
}

} // namespace SurgicalCore::Simulation
