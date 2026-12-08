#include "procedural_tissue.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace SurgicalCore::Simulation {

void LayeredTissueBuilder::build(TissueVolume& volume) {
    const uint32_t width = volume.width();
    const uint32_t height = volume.height();
    const uint32_t depth = volume.depth();
    const Vec3f pitch = volume.pitch_um();

    const float period_um = std::max(config_.basement_undulation_period_um, 1.0f);
    const float freq_x = (2.0f * std::numbers::pi_v<float>) / period_um;
    const float freq_y = 0.75f * freq_x;

    #pragma omp parallel for collapse(2) schedule(static)
    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            const float x_um = x * pitch.x;
            const float y_um = y * pitch.y;

            // Compute undulating basement membrane boundary depth using 2D harmonic surface
            const float basement_undulation = config_.basement_undulation_amplitude_um * (
                std::sin(x_um * freq_x) * std::cos(y_um * freq_y) +
                0.3f * std::sin(2.0f * x_um * freq_x + 1.2f)
            );
            const float surface_limit_um = config_.surface_layer_thickness_um;
            const float basement_limit_um =
                surface_limit_um + config_.epithelium_thickness_mean_um + basement_undulation;
            const float subsurface_limit_um =
                basement_limit_um + config_.subsurface_stroma_thickness_um;

            for (uint32_t z = 0; z < depth; ++z) {
                const float z_um = z * pitch.z;

                VoxelSample sample;
                if (z_um < surface_limit_um) {
                    // Superficial boundary layer: dense optical interface, high refractive index
                    sample.refractive_index = 1.48f;
                    sample.scattering_coeff_mm = 65.0f;
                    sample.anisotropy_g = 0.88f;
                    sample.backscatter_efficiency = 0.12f;
                    sample.classification = HistologyClass::SURFACE_LAYER;
                } else if (z_um < basement_limit_um) {
                    // Surface epithelium: cellular layer with moderate scattering
                    sample.refractive_index = 1.37f;
                    sample.scattering_coeff_mm = 20.0f;
                    sample.anisotropy_g = 0.91f;
                    sample.backscatter_efficiency = 0.035f;
                    sample.classification = HistologyClass::SURFACE_EPITHELIUM;
                } else if (std::abs(z_um - basement_limit_um) < pitch.z * 1.5f) {
                    // Basement membrane interface
                    sample.refractive_index = 1.39f;
                    sample.scattering_coeff_mm = 30.0f;
                    sample.anisotropy_g = 0.90f;
                    sample.backscatter_efficiency = 0.06f;
                    sample.classification = HistologyClass::BASEMENT_MEMBRANE;
                } else if (z_um < subsurface_limit_um) {
                    // Subsurface stroma: fine fibrillar matrix and microvasculature
                    sample.refractive_index = 1.40f;
                    sample.scattering_coeff_mm = 32.0f;
                    sample.anisotropy_g = 0.89f;
                    sample.backscatter_efficiency = 0.055f;
                    sample.classification = HistologyClass::SUBSURFACE_STROMA;
                } else {
                    // Deep stroma: dense collagenous connective tissue bundles
                    sample.refractive_index = 1.42f;
                    sample.scattering_coeff_mm = 45.0f;
                    sample.anisotropy_g = 0.87f;
                    sample.backscatter_efficiency = 0.08f;
                    sample.classification = HistologyClass::DEEP_STROMA;
                }

                volume.set_sample(x, y, z, sample);
            }
        }
    }
}

void BenignStructureDecorator::build(TissueVolume& volume) {
    if (base_builder_) {
        base_builder_->build(volume);
    }

    const float total_w_um = volume.width() * volume.pitch_um().x;
    const float total_h_um = volume.height() * volume.pitch_um().y;

    // Deterministic placement across volume
    for (uint32_t i = 0; i < num_tubular_ducts_; ++i) {
        const float dx = (i + 1.0f) * total_w_um / (num_tubular_ducts_ + 1.0f);
        const float dy = total_h_um * 0.45f + (i % 2 == 0 ? 50.0f : -50.0f);
        embed_tubular_duct(volume, dx, dy);
    }

    for (uint32_t j = 0; j < num_lobular_glands_; ++j) {
        const float gx = total_w_um * 0.3f + j * 120.0f;
        const float gy = total_h_um * 0.6f + (j % 2 == 0 ? 40.0f : -40.0f);
        const float gz = 140.0f + j * 30.0f; // in mid-stroma
        embed_lobular_gland(volume, gx, gy, gz);
    }
}

void BenignStructureDecorator::embed_tubular_duct(
    TissueVolume& volume,
    float center_x_um,
    float center_y_um
) {
    const float outer_radius_um = 35.0f;
    const float inner_lumen_wall_radius_um = 15.0f;
    const float tilt_rad = 0.15f; // Physiological oblique ductal orientation

    const int32_t r_voxels = static_cast<int32_t>(outer_radius_um / volume.pitch_um().x) + 2;

    for (int32_t z = 0; z < static_cast<int32_t>(volume.depth()); ++z) {
        const float z_um = z * volume.pitch_um().z;
        const float current_x_um = center_x_um + std::tan(tilt_rad) * z_um;

        int32_t cx, cy, cz;
        volume.um_to_voxel(current_x_um, center_y_um, z_um, cx, cy, cz);

        for (int32_t dy = -r_voxels; dy <= r_voxels; ++dy) {
            for (int32_t dx = -r_voxels; dx <= r_voxels; ++dx) {
                const int32_t px = cx + dx;
                const int32_t py = cy + dy;
                if (!volume.in_bounds(px, py, z)) continue;

                const float dist_um = std::sqrt(
                    (dx * volume.pitch_um().x) * (dx * volume.pitch_um().x) +
                    (dy * volume.pitch_um().y) * (dy * volume.pitch_um().y)
                );

                if (dist_um <= inner_lumen_wall_radius_um) {
                    // Dense inner ductal core / inspissated luminal material
                    VoxelSample s;
                    s.refractive_index = 1.52f;
                    s.scattering_coeff_mm = 80.0f;
                    s.anisotropy_g = 0.85f;
                    s.backscatter_efficiency = 0.15f;
                    s.classification = HistologyClass::BENIGN_GLANDULAR_STRUCTURE;
                    volume.set_sample(px, py, z, s);
                } else if (dist_um <= outer_radius_um) {
                    // Outer epithelial duct sheath
                    VoxelSample s;
                    s.refractive_index = 1.38f;
                    s.scattering_coeff_mm = 24.0f;
                    s.anisotropy_g = 0.90f;
                    s.backscatter_efficiency = 0.04f;
                    s.classification = HistologyClass::BENIGN_GLANDULAR_STRUCTURE;
                    volume.set_sample(px, py, z, s);
                }
            }
        }
    }
}

void BenignStructureDecorator::embed_lobular_gland(
    TissueVolume& volume,
    float center_x_um,
    float center_y_um,
    float center_z_um
) {
    const float gland_rx_um = 45.0f;
    const float gland_ry_um = 35.0f;
    const float gland_rz_um = 40.0f;

    int32_t cx, cy, cz;
    volume.um_to_voxel(center_x_um, center_y_um, center_z_um, cx, cy, cz);
    const int32_t rx_vox = static_cast<int32_t>(gland_rx_um / volume.pitch_um().x) + 1;
    const int32_t ry_vox = static_cast<int32_t>(gland_ry_um / volume.pitch_um().y) + 1;
    const int32_t rz_vox = static_cast<int32_t>(gland_rz_um / volume.pitch_um().z) + 1;

    for (int32_t dz = -rz_vox; dz <= rz_vox; ++dz) {
        for (int32_t dy = -ry_vox; dy <= ry_vox; ++dy) {
            for (int32_t dx = -rx_vox; dx <= rx_vox; ++dx) {
                const int32_t px = cx + dx;
                const int32_t py = cy + dy;
                const int32_t pz = cz + dz;
                if (!volume.in_bounds(px, py, pz)) continue;

                const float nx = (dx * volume.pitch_um().x) / gland_rx_um;
                const float ny = (dy * volume.pitch_um().y) / gland_ry_um;
                const float nz = (dz * volume.pitch_um().z) / gland_rz_um;

                // Multilobular modulation
                const float radius_sq = nx * nx + ny * ny + nz * nz;
                const float lobular_mod = 0.15f * (std::sin(4.0f * nx) + std::cos(4.0f * ny));

                if (radius_sq + lobular_mod <= 1.0f) {
                    // Benign acinar/lobular gland with distinct cellular reflectance
                    VoxelSample s;
                    s.refractive_index = 1.46f;
                    s.scattering_coeff_mm = 55.0f;
                    s.anisotropy_g = 0.88f;
                    s.backscatter_efficiency = 0.09f;
                    s.classification = HistologyClass::BENIGN_GLANDULAR_STRUCTURE;
                    volume.set_sample(px, py, pz, s);
                }
            }
        }
    }
}

void InflammationDecorator::build(TissueVolume& volume) {
    if (base_builder_) {
        base_builder_->build(volume);
    }

    const float total_w_um = volume.width() * volume.pitch_um().x;
    const float total_h_um = volume.height() * volume.pitch_um().y;

    for (uint32_t i = 0; i < num_clusters_; ++i) {
        const float cx = total_w_um * (0.25f + 0.5f * (i % 2));
        const float cy = total_h_um * (0.3f + 0.35f * (i / 2));
        const float cz = 160.0f + 25.0f * i;
        const float radius = 25.0f + 5.0f * (i % 3);
        inject_inflammatory_cluster(volume, cx, cy, cz, radius);
    }
}

void InflammationDecorator::inject_inflammatory_cluster(
    TissueVolume& volume,
    float center_x_um,
    float center_y_um,
    float center_z_um,
    float radius_um
) {
    int32_t cx, cy, cz;
    volume.um_to_voxel(center_x_um, center_y_um, center_z_um, cx, cy, cz);
    const int32_t r_vox = static_cast<int32_t>(radius_um / volume.pitch_um().x) + 1;

    for (int32_t dz = -r_vox; dz <= r_vox; ++dz) {
        for (int32_t dy = -r_vox; dy <= r_vox; ++dy) {
            for (int32_t dx = -r_vox; dx <= r_vox; ++dx) {
                const int32_t px = cx + dx;
                const int32_t py = cy + dy;
                const int32_t pz = cz + dz;
                if (!volume.in_bounds(px, py, pz)) continue;

                const float d_um = std::sqrt(
                    (dx * volume.pitch_um().x) * (dx * volume.pitch_um().x) +
                    (dy * volume.pitch_um().y) * (dy * volume.pitch_um().y) +
                    (dz * volume.pitch_um().z) * (dz * volume.pitch_um().z)
                );

                if (d_um <= radius_um) {
                    // Dense inflammatory infiltrate: packed immune cells with elevated nuclear backscatter
                    VoxelSample s;
                    s.refractive_index = 1.39f;
                    s.scattering_coeff_mm = 50.0f;
                    s.anisotropy_g = 0.92f;
                    s.backscatter_efficiency = 0.075f;
                    s.classification = HistologyClass::BENIGN_INFLAMMATION;
                    volume.set_sample(px, py, pz, s);
                }
            }
        }
    }
}

} // namespace SurgicalCore::Simulation
