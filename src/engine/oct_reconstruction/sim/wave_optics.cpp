#include "wave_optics.hpp"
#include <algorithm>
#include <cmath>

namespace SurgicalCore::Simulation {

RawInterferogram LCOCTInterferometryEngine::simulate_b_scan(
    const TissueVolume& volume,
    uint32_t y_slice,
    uint8_t phase_step_index,
    float reference_power_ratio
) {
    const uint32_t width = volume.width();
    const uint32_t depth = volume.depth();
    const Vec3f pitch = volume.pitch_um();

    RawInterferogram frame;
    frame.line_count = width;
    frame.pixels_per_line = depth;
    frame.phase_step_index = phase_step_index;
    frame.pixel_data.resize(static_cast<size_t>(width) * depth, 0);

    const float k0 = source_.center_wavenumber_inv_um();
    const float l_coh = source_.coherence_length_um();
    const float lambda_um = source_.center_wavelength_nm * 1e-3f;
    const float phase_shift = phase_step_index * (std::numbers::pi_v<float> / 2.0f);

    const float E_ref = std::sqrt(reference_power_ratio);

    #pragma omp parallel for schedule(dynamic)
    for (uint32_t x = 0; x < width; ++x) {
        float cumulative_attenuation = 0.0f;

        for (uint32_t z = 0; z < depth; ++z) {
            const VoxelSample sample = volume.get_sample(x, y_slice, z);
            const float z_um = z * pitch.z;

            // Optical attenuation Beer-Lambert accumulation (dz in mm)
            const float dz_mm = pitch.z * 1e-3f;
            cumulative_attenuation += sample.scattering_coeff_mm * dz_mm;
            const float transmission = std::exp(-2.0f * cumulative_attenuation);

            // Confocal spatial gating response (centered dynamically around z)
            const float confocal_gate = objective_.axial_gate(0.0f, lambda_um);

            // Backscatter amplitude
            const float E_sample = std::sqrt(sample.backscatter_efficiency * transmission * confocal_gate);

            // Optical path length in tissue
            const float opl_um = z_um * sample.refractive_index;
            const float fringe_phase = 2.0f * k0 * opl_um + phase_shift;

            // Coherence envelope dampening
            const float coherence_factor = std::exp(-4.0f * std::log(2.0f) * (opl_um * opl_um) / (l_coh * l_coh * 1000.0f));

            // Interference intensity: |E_r + E_s|^2 = I_r + I_s + 2*Re(E_r*E_s)
            const float I_interference = (E_ref * E_ref) + (E_sample * E_sample) +
                                         2.0f * E_ref * E_sample * coherence_factor * std::cos(fringe_phase);

            // Quantize to 16-bit sensor ADC (scaled to 0 - 65535)
            const float normalized_adc = std::clamp(I_interference * 4000.0f, 0.0f, 65535.0f);
            frame.pixel_data[static_cast<size_t>(z) * width + x] = static_cast<uint16_t>(normalized_adc);
        }
    }

    return frame;
}

std::vector<float> LCOCTInterferometryEngine::simulate_reconstructed_b_scan(
    const TissueVolume& volume,
    uint32_t y_slice
) {
    const uint32_t width = volume.width();
    const uint32_t depth = volume.depth();
    const Vec3f pitch = volume.pitch_um();

    std::vector<float> b_scan(static_cast<size_t>(width) * depth, 0.0f);

    #pragma omp parallel for schedule(static)
    for (uint32_t x = 0; x < width; ++x) {
        float cumulative_attenuation = 0.0f;
        for (uint32_t z = 0; z < depth; ++z) {
            const VoxelSample sample = volume.get_sample(x, y_slice, z);
            const float dz_mm = pitch.z * 1e-3f;
            cumulative_attenuation += sample.scattering_coeff_mm * dz_mm;
            const float transmission = std::exp(-2.0f * cumulative_attenuation);

            // Envelope intensity in logarithmic decibels (typical OCT display: 30 - 90 dB)
            const float reflectivity = sample.backscatter_efficiency * transmission;
            const float log_reflectivity = (reflectivity > 1e-8f) ? 10.0f * std::log10(reflectivity) + 90.0f : 0.0f;

            b_scan[static_cast<size_t>(z) * width + x] = std::clamp(log_reflectivity, 0.0f, 100.0f);
        }
    }

    return b_scan;
}

} // namespace SurgicalCore::Simulation
