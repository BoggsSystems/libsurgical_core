#pragma once

#include "renderer_types.hpp"

namespace SurgicalCore::Renderer {

// Computes digital histology pseudocolor stains and optical shading
class PseudocolorShader {
public:
    PseudocolorShader() = default;

    // Evaluates RGBA color given optical reflectivity (dB), depth (um), and selected mode
    [[nodiscard]] ColorRGBA32F evaluate(
        float reflectivity_db,
        float depth_um,
        PseudocolorMode mode) const noexcept;

    // Direct Digital H&E Staining:
    // Low dB (20-35 dB): Clear interstitial background
    // Mid dB (35-55 dB): Eosin Pink stroma / collagen
    // High dB (55-80+ dB): Deep Violet Hematoxylin cellular nuclei / malignant clusters
    [[nodiscard]] ColorRGBA32F evaluate_digital_he(float reflectivity_db, float depth_um) const noexcept;

    // Inverted confocal mode (fluorescence contrast)
    [[nodiscard]] ColorRGBA32F evaluate_confocal_inverted(float reflectivity_db) const noexcept;

    // Optical attenuation compensation mapping
    [[nodiscard]] ColorRGBA32F evaluate_attenuation_heat(float reflectivity_db, float depth_um) const noexcept;

    // Classic grayscale optical backscatter
    [[nodiscard]] ColorRGBA32F evaluate_grayscale(float reflectivity_db) const noexcept;
};

} // namespace SurgicalCore::Renderer
