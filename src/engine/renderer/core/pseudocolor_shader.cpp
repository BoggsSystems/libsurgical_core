#include "pseudocolor_shader.hpp"

#include <algorithm>
#include <cmath>

namespace SurgicalCore::Renderer {

ColorRGBA32F PseudocolorShader::evaluate(
    float reflectivity_db,
    float depth_um,
    PseudocolorMode mode) const noexcept {
    switch (mode) {
        case PseudocolorMode::DIGITAL_HE:
            return evaluate_digital_he(reflectivity_db, depth_um);
        case PseudocolorMode::CONFOCAL_INVERTED:
            return evaluate_confocal_inverted(reflectivity_db);
        case PseudocolorMode::OPTICAL_ATTENUATION:
            return evaluate_attenuation_heat(reflectivity_db, depth_um);
        case PseudocolorMode::OCT_GRAYSCALE:
        default:
            return evaluate_grayscale(reflectivity_db);
    }
}

ColorRGBA32F PseudocolorShader::evaluate_digital_he(float reflectivity_db, float depth_um) const noexcept {
    // Depth attenuation compensation: boost deep signals by ~0.015 dB / um
    float comp_db = reflectivity_db + depth_um * 0.012f;

    // Normalize signal into [0.0, 1.0] over typical [25.0, 75.0] dB dynamic range
    float norm = std::clamp((comp_db - 25.0f) / 50.0f, 0.0f, 1.0f);

    // Three-phase histology gradient:
    // 1. Background / Interstitial: White / Light Pink tint (RGB: 0.98, 0.95, 0.97)
    // 2. Eosin Pink (Stroma / Collagen): (RGB: 0.92, 0.38, 0.58)
    // 3. Hematoxylin Violet (Nuclei / High cellular density): (RGB: 0.20, 0.05, 0.42)
    ColorRGBA32F out;
    if (norm < 0.25f) {
        // Interstitial tissue: mostly transparent
        float t = norm / 0.25f;
        out.r = 0.98f;
        out.g = 0.95f;
        out.b = 0.97f;
        out.a = t * 0.15f; // very low opacity
    } else if (norm < 0.65f) {
        // Eosin dominant: collagen stroma & cytoplasm
        float t = (norm - 0.25f) / 0.40f;
        out.r = 0.98f + t * (0.92f - 0.98f);
        out.g = 0.95f + t * (0.38f - 0.95f);
        out.b = 0.97f + t * (0.58f - 0.97f);
        out.a = 0.15f + t * 0.55f; // increasing opacity
    } else {
        // Hematoxylin dominant: hypercellular nuclei / tumor nests
        float t = (norm - 0.65f) / 0.35f;
        out.r = 0.92f + t * (0.20f - 0.92f);
        out.g = 0.38f + t * (0.05f - 0.38f);
        out.b = 0.58f + t * (0.42f - 0.58f);
        out.a = 0.70f + t * 0.28f; // dense opacity
    }
    return out;
}

ColorRGBA32F PseudocolorShader::evaluate_confocal_inverted(float reflectivity_db) const noexcept {
    float norm = std::clamp((reflectivity_db - 20.0f) / 60.0f, 0.0f, 1.0f);
    // Inverted confocal / fluorescein stain: high reflectivity -> bright emerald green / yellow
    ColorRGBA32F out;
    out.r = norm * 0.3f;
    out.g = std::sqrt(norm);
    out.b = norm * 0.2f;
    out.a = norm * 0.9f;
    return out;
}

ColorRGBA32F PseudocolorShader::evaluate_attenuation_heat(float reflectivity_db, float depth_um) const noexcept {
    float norm = std::clamp((reflectivity_db - 20.0f) / 60.0f, 0.0f, 1.0f);
    float depth_norm = std::clamp(depth_um / 1500.0f, 0.0f, 1.0f);

    // Heatmap: Blue (cold/deep) -> Green -> Yellow -> Red (hot/superficial)
    ColorRGBA32F out;
    out.r = norm;
    out.g = 1.0f - std::abs(norm - 0.5f) * 2.0f;
    out.b = 1.0f - depth_norm;
    out.a = norm * 0.85f;
    return out;
}

ColorRGBA32F PseudocolorShader::evaluate_grayscale(float reflectivity_db) const noexcept {
    float norm = std::clamp((reflectivity_db - 20.0f) / 60.0f, 0.0f, 1.0f);
    ColorRGBA32F out;
    out.r = norm;
    out.g = norm;
    out.b = norm;
    out.a = norm * 0.95f;
    return out;
}

} // namespace SurgicalCore::Renderer
