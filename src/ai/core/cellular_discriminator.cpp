#include "cellular_discriminator.hpp"
#include <cmath>
#include <algorithm>

namespace SurgicalCore::AI {

CellularDiscriminator::CellularDiscriminator(const ModelConfig& config)
    : config_(config) {}

CellularFeatures CellularDiscriminator::extract_features(
    const Reconstruction::SVOVolume& volume,
    uint32_t x,
    uint32_t y,
    uint32_t z
) const {
    CellularFeatures f;
    f.reflectivity_db = volume.get_voxel(x, y, z);

    // Compute 3D gradient magnitude via central differences
    const float dx = (volume.get_voxel(x + 1, y, z) - volume.get_voxel(x - 1, y, z)) * 0.5f;
    const float dy = (volume.get_voxel(x, y + 1, z) - volume.get_voxel(x, y - 1, z)) * 0.5f;
    const float dz = (volume.get_voxel(x, y, z + 1) - volume.get_voxel(x, y, z - 1)) * 0.5f;
    f.gradient_magnitude = std::sqrt(dx * dx + dy * dy + dz * dz);

    // Compute local 3x3x3 variance (texture roughness / N:C ratio proxy)
    float sum = 0.0f;
    float sum_sq = 0.0f;
    int count = 0;

    for (int dz_i = -1; dz_i <= 1; ++dz_i) {
        for (int dy_i = -1; dy_i <= 1; ++dy_i) {
            for (int dx_i = -1; dx_i <= 1; ++dx_i) {
                const float val = volume.get_voxel(x + dx_i, y + dy_i, z + dz_i);
                sum += val;
                sum_sq += val * val;
                count++;
            }
        }
    }
    const float mean = sum / count;
    f.local_variance = std::max(0.0f, (sum_sq / count) - (mean * mean));

    // Boundary morphology detection: high gradient along peripheral rim with dark outer halo
    if (config_.enable_boundary_morphology) {
        if (f.gradient_magnitude > 8.0f && f.reflectivity_db > 40.0f) {
            f.boundary_polarity_score = std::min(1.0f, f.gradient_magnitude / 20.0f);
        }
    }

    // Stromal cleft detection: check if outer shell voxels have low reflectivity (< 20 dB)
    if (config_.enable_stromal_cleft_detection) {
        float min_shell = 100.0f;
        for (int dz_i = -2; dz_i <= 2; dz_i += 2) {
            for (int dx_i = -2; dx_i <= 2; dx_i += 2) {
                const float shell_val = volume.get_voxel(x + dx_i, y, z + dz_i);
                if (shell_val < min_shell) min_shell = shell_val;
            }
        }
        if (min_shell < 25.0f && f.reflectivity_db > 35.0f) {
            f.cleft_halo_score = (25.0f - min_shell) / 25.0f;
        }
    }

    // Structural continuity: check vertical column connection to surface layer (z < 25)
    if (config_.enable_structural_continuity_tracing && z > 30) {
        bool path_connected = true;
        for (uint32_t step_z = 0; step_z < z; step_z += 5) {
            if (volume.get_voxel(x, y, step_z) < 30.0f) {
                path_connected = false;
                break;
            }
        }
        f.connected_to_surface_layer = path_connected;
    }

    return f;
}

std::pair<float, TissueClass> CellularDiscriminator::classify_voxel(
    const Reconstruction::SVOVolume& volume,
    uint32_t x,
    uint32_t y,
    uint32_t z
) const {
    const auto f = extract_features(volume, x, y, z);
    const float z_um = z * volume.pitch_um().z;

    // 1. Superficial Surface Layer (z < 20 um)
    if (z_um < 20.0f) {
        return {0.0f, TissueClass::NORMAL_TISSUE};
    }

    // 2. Structural continuity check: deep column connected to surface with high central shaft
    if (config_.enable_structural_continuity_tracing && f.connected_to_surface_layer) {
        if (f.reflectivity_db > 55.0f) {
            return {0.05f, TissueClass::ADNEXAL_OR_STROMAL_FEATURE};
        }
    }

    // 3. Dense Inflammation check: packed clusters with moderate reflectivity and low clefting
    if (config_.enable_inflammation_filtering) {
        if (f.reflectivity_db > 35.0f && f.reflectivity_db < 52.0f &&
            f.cleft_halo_score < 0.15f && f.boundary_polarity_score < 0.2f &&
            f.local_variance > 15.0f) {
            return {0.10f, TissueClass::BENIGN_INFLAMMATION};
        }
    }

    // 4. Infiltrative pathology: narrow strands with high local contrast in deep stroma
    if (f.reflectivity_db > 48.0f && f.gradient_magnitude > 12.0f && z_um > 80.0f) {
        float prob = 0.88f + std::min(0.12f, f.gradient_magnitude * 0.005f);
        return {prob, TissueClass::INFILTRATIVE_PATHOLOGY};
    }

    // 5. Target pathology: solid nest with boundary polarity and/or stromal clefting
    if (f.reflectivity_db > 40.0f && (f.boundary_polarity_score > 0.35f || f.cleft_halo_score > 0.30f)) {
        float prob = 0.80f + 0.15f * f.boundary_polarity_score + 0.05f * f.cleft_halo_score;
        return {std::min(0.99f, prob), TissueClass::TARGET_PATHOLOGY};
    }

    // 6. Dense hyper-reflective lesion in mid-stroma
    if (f.reflectivity_db > 68.0f && z_um > 50.0f) {
        return {0.92f, TissueClass::TARGET_PATHOLOGY};
    }

    // Normal background stroma
    return {0.02f, TissueClass::NORMAL_TISSUE};
}

} // namespace SurgicalCore::AI
