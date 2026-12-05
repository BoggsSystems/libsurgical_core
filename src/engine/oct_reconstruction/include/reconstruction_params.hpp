#pragma once

#include <cstdint>
#include <string>

namespace SurgicalCore::Reconstruction {

enum class WindowFunction : uint8_t {
    RECTANGULAR = 0,
    HANNING = 1,
    HAMMING = 2,
    GAUSSIAN = 3
};

struct ReconstructionParams {
    uint32_t raw_width{512};              // Lateral A-scans per B-scan (e.g. 512, 1024, 2048)
    uint32_t raw_depth{512};              // Spectral bins / axial pixels (e.g. 512, 1024, 2048)
    float center_wavelength_nm{800.0f};   // Central SLD wavelength
    float bandwidth_nm{150.0f};           // Spectral bandwidth FWHM

    // Phase dispersion compensation coefficients: Phi(k) = a2*(k-k0)^2 + a3*(k-k0)^3
    float dispersion_a2{1.2e-4f};         // 2nd order group velocity dispersion
    float dispersion_a3{2.5e-7f};         // 3rd order higher-order dispersion

    WindowFunction window{WindowFunction::HANNING};
    float gaussian_sigma{0.35f};

    // Dynamic Range Decibel Mapping
    float min_db{0.0f};                   // Noise floor threshold (dB)
    float max_db{95.0f};                  // Peak signal saturation (dB)

    // Physical Voxel Pitch in microns
    float voxel_pitch_x_um{1.2f};
    float voxel_pitch_y_um{1.2f};
    float voxel_pitch_z_um{1.2f};

    bool enable_dc_subtraction{true};
    bool enable_dispersion_compensation{true};
    bool enable_kspace_resampling{true};
};

} // namespace SurgicalCore::Reconstruction
