#pragma once

#include "tissue_model.hpp"
#include <vector>
#include <cmath>
#include <numbers>

namespace SurgicalCore::Simulation {

struct LightSource {
    float center_wavelength_nm{800.0f};
    float bandwidth_nm{150.0f};

    [[nodiscard]] float center_wavenumber_inv_um() const noexcept {
        return (2.0f * std::numbers::pi_v<float>) / (center_wavelength_nm * 1e-3f);
    }

    [[nodiscard]] float coherence_length_um() const noexcept {
        const float l0 = center_wavelength_nm * 1e-3f;
        const float dl = bandwidth_nm * 1e-3f;
        return (2.0f * std::log(2.0f) / std::numbers::pi_v<float>) * (l0 * l0 / dl);
    }
};

struct ConfocalObjective {
    float numerical_aperture{0.50f};
    float line_focus_width_um{1.2f};

    // Confocal axial intensity response
    [[nodiscard]] float axial_gate(float delta_z_um, float lambda_um) const noexcept {
        if (std::abs(delta_z_um) < 1e-5f) return 1.0f;
        const float arg = (std::numbers::pi_v<float> * numerical_aperture * numerical_aperture * delta_z_um) / lambda_um;
        const float sinc = std::sin(arg) / arg;
        return sinc * sinc;
    }
};

struct RawInterferogram {
    uint32_t line_count{0};
    uint32_t pixels_per_line{0};
    uint64_t timestamp_ns{0};
    uint8_t phase_step_index{0}; // 0 = 0 deg, 1 = 90 deg, 2 = 180 deg, 3 = 270 deg
    std::vector<uint16_t> pixel_data;
};

class LCOCTInterferometryEngine {
public:
    LCOCTInterferometryEngine(LightSource source = {}, ConfocalObjective objective = {})
        : source_(source), objective_(objective) {}

    // Simulates a single 2D B-scan interferogram slice at y_slice
    [[nodiscard]] RawInterferogram simulate_b_scan(
        const TissueVolume& volume,
        uint32_t y_slice,
        uint8_t phase_step_index = 0,
        float reference_power_ratio = 10.0f
    );

    // Direct envelope-detected 3D B-scan reconstruction (instant spatial view)
    [[nodiscard]] std::vector<float> simulate_reconstructed_b_scan(
        const TissueVolume& volume,
        uint32_t y_slice
    );

private:
    LightSource source_;
    ConfocalObjective objective_;
};

} // namespace SurgicalCore::Simulation
