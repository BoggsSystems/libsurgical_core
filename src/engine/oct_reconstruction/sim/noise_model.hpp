#pragma once

#include "wave_optics.hpp"
#include <random>

namespace SurgicalCore::Simulation {

class INoiseModel {
public:
    virtual ~INoiseModel() = default;
    virtual void apply_noise(RawInterferogram& frame) = 0;
};

class RealisticDetectorNoise : public INoiseModel {
public:
    explicit RealisticDetectorNoise(
        float speckle_contrast = 0.25f,
        float readout_noise_std = 8.0f,
        uint32_t seed = 42
    ) : speckle_contrast_(speckle_contrast),
        readout_noise_std_(readout_noise_std),
        rng_(seed) {}

    void apply_noise(RawInterferogram& frame) override;

private:
    float speckle_contrast_;
    float readout_noise_std_;
    std::mt19937 rng_;
};

} // namespace SurgicalCore::Simulation
