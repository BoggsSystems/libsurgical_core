#include "pathology_generator.hpp"
#include <cmath>
#include <numbers>

namespace SurgicalCore::Simulation {

void SolidNodularGenerator::inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) {
    int32_t cx, cy, cz;
    volume.um_to_voxel(center_um.x, center_um.y, center_um.z, cx, cy, cz);

    const float outer_total_radius_um = radius_um + cleft_thickness_um_;
    const int32_t r_vox = static_cast<int32_t>(outer_total_radius_um / volume.pitch_um().x) + 2;

    for (int32_t dz = -r_vox; dz <= r_vox; ++dz) {
        for (int32_t dy = -r_vox; dy <= r_vox; ++dy) {
            for (int32_t dx = -r_vox; dx <= r_vox; ++dx) {
                const int32_t px = cx + dx;
                const int32_t py = cy + dy;
                const int32_t pz = cz + dz;
                if (!volume.in_bounds(px, py, pz)) continue;

                // Slightly asymmetric lobular ellipsoid
                const float dist_um = std::sqrt(
                    (dx * volume.pitch_um().x) * (dx * volume.pitch_um().x) +
                    (dy * volume.pitch_um().y) * (dy * volume.pitch_um().y) +
                    1.4f * (dz * volume.pitch_um().z) * (dz * volume.pitch_um().z)
                );

                if (dist_um <= radius_um) {
                    VoxelSample s;
                    if (dist_um >= radius_um - rim_depth_um_) {
                        // Peripheral cellular polarity rim: closely packed aligned nuclei, high backscatter
                        s.refractive_index = 1.41f;
                        s.scattering_coeff_mm = 60.0f;
                        s.anisotropy_g = 0.90f;
                        s.backscatter_efficiency = 0.10f;
                    } else {
                        // Central solid tumor nodule: dense hypercellular core
                        s.refractive_index = 1.39f;
                        s.scattering_coeff_mm = 42.0f;
                        s.anisotropy_g = 0.89f;
                        s.backscatter_efficiency = 0.07f;
                    }
                    s.classification = HistologyClass::TARGET_NODULAR;
                    volume.set_sample(px, py, pz, s);
                } else if (dist_um <= outer_total_radius_um) {
                    // Peritumoral stromal cleft / low-scattering fluid halo
                    VoxelSample s;
                    s.refractive_index = 1.34f;
                    s.scattering_coeff_mm = 5.0f;
                    s.anisotropy_g = 0.95f;
                    s.backscatter_efficiency = 0.005f;
                    s.classification = HistologyClass::NORMAL_STROMA;
                    volume.set_sample(px, py, pz, s);
                }
            }
        }
    }
}

void InfiltrativeStrandGenerator::inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) {
    // 1. Small central core
    SolidNodularGenerator core_gen(4.0f, 2.0f);
    core_gen.inject_lesion(volume, center_um, radius_um * 0.35f);

    // 2. Radiating infiltrative cords (10-25 um thick)
    for (uint32_t i = 0; i < num_strands_; ++i) {
        const float angle =
            (i * 2.0f * std::numbers::pi_v<float>) / num_strands_ + (i % 2 == 0 ? 0.15f : -0.15f);
        const float z_tilt = (static_cast<int>(i % 3) - 1) * 0.35f;

        const uint32_t num_steps = 40;
        const float step_len_um = radius_um / num_steps;

        for (uint32_t step = 0; step < num_steps; ++step) {
            const float r = step * step_len_um;
            const float meander = 10.0f * std::sin(r * 0.1f);
            const float px_um = center_um.x + r * std::cos(angle) + meander * (-std::sin(angle));
            const float py_um = center_um.y + r * std::sin(angle) + meander * (std::cos(angle));
            const float pz_um = center_um.z + r * z_tilt + (step * 0.5f);

            int32_t vx, vy, vz;
            volume.um_to_voxel(px_um, py_um, pz_um, vx, vy, vz);

            const int32_t cord_r_vox = static_cast<int32_t>(max_strand_radius_um_ / volume.pitch_um().x);

            for (int32_t dz = -cord_r_vox; dz <= cord_r_vox; ++dz) {
                for (int32_t dy = -cord_r_vox; dy <= cord_r_vox; ++dy) {
                    for (int32_t dx = -cord_r_vox; dx <= cord_r_vox; ++dx) {
                        const int32_t tx = vx + dx;
                        const int32_t ty = vy + dy;
                        const int32_t tz = vz + dz;
                        if (!volume.in_bounds(tx, ty, tz)) continue;

                        const float d = std::sqrt(
                            (dx * volume.pitch_um().x) * (dx * volume.pitch_um().x) +
                            (dy * volume.pitch_um().y) * (dy * volume.pitch_um().y) +
                            (dz * volume.pitch_um().z) * (dz * volume.pitch_um().z)
                        );

                        if (d <= max_strand_radius_um_) {
                            // Infiltrative desmoplastic strand: high nuclear density
                            VoxelSample s;
                            s.refractive_index = 1.42f;
                            s.scattering_coeff_mm = 55.0f;
                            s.anisotropy_g = 0.88f;
                            s.backscatter_efficiency = 0.09f;
                            s.classification = HistologyClass::INFILTRATIVE_PATHOLOGY;
                            volume.set_sample(tx, ty, tz, s);
                        }
                    }
                }
            }
        }
    }
}

void InvasiveNestGenerator::inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) {
    int32_t cx, cy, cz;
    volume.um_to_voxel(center_um.x, center_um.y, center_um.z, cx, cy, cz);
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
                    VoxelSample s;
                    s.refractive_index = 1.40f;
                    s.scattering_coeff_mm = 48.0f;
                    s.anisotropy_g = 0.89f;
                    s.backscatter_efficiency = 0.08f;
                    s.classification = HistologyClass::INVASIVE_NESTS;
                    volume.set_sample(px, py, pz, s);
                }
            }
        }
    }

    // Embed concentric hyper-reflective dense foci inside the invasive nest
    for (uint32_t k = 0; k < num_dense_foci_; ++k) {
        const float fx = center_um.x + (k - 1.0f) * (radius_um * 0.45f);
        const float fy = center_um.y + (static_cast<int>((k % 2) * 2) - 1) * (radius_um * 0.3f);
        const float fz = center_um.z;
        const float focus_radius_um = 18.0f;

        int32_t fcx, fcy, fcz;
        volume.um_to_voxel(fx, fy, fz, fcx, fcy, fcz);
        const int32_t fr_vox = static_cast<int32_t>(focus_radius_um / volume.pitch_um().x) + 1;

        for (int32_t dz = -fr_vox; dz <= fr_vox; ++dz) {
            for (int32_t dy = -fr_vox; dy <= fr_vox; ++dy) {
                for (int32_t dx = -fr_vox; dx <= fr_vox; ++dx) {
                    const int32_t px = fcx + dx;
                    const int32_t py = fcy + dy;
                    const int32_t pz = fcz + dz;
                    if (!volume.in_bounds(px, py, pz)) continue;

                    const float dist = std::sqrt(
                        (dx * volume.pitch_um().x) * (dx * volume.pitch_um().x) +
                        (dy * volume.pitch_um().y) * (dy * volume.pitch_um().y) +
                        (dz * volume.pitch_um().z) * (dz * volume.pitch_um().z)
                    );

                    if (dist <= focus_radius_um) {
                        // Concentric dense focus: tightly packed lamellae / microcalcified core, high backscatter
                        VoxelSample s;
                        s.refractive_index = 1.50f;
                        s.scattering_coeff_mm = 85.0f;
                        s.anisotropy_g = 0.84f;
                        s.backscatter_efficiency = 0.16f;
                        s.classification = HistologyClass::INVASIVE_NESTS;
                        volume.set_sample(px, py, pz, s);
                    }
                }
            }
        }
    }
}

void SuperficialSpreadGenerator::inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) {
    (void)radius_um;
    // Intraepithelial lateral scatter: individual atypical cells migrating through the superficial epithelium
    const float base_z_um = 75.0f; // Basement membrane baseline
    const uint32_t num_atypical_cells = 80;

    for (uint32_t i = 0; i < num_atypical_cells; ++i) {
        const float r = lateral_spread_radius_um_ * std::sqrt((i + 0.5f) / num_atypical_cells);
        const float theta = i * 2.39996323f; // Golden ratio angle
        const float cell_x = center_um.x + r * std::cos(theta);
        const float cell_y = center_um.y + r * std::sin(theta);
        const float cell_z = base_z_um - (i % 4) * 8.0f;

        int32_t cx, cy, cz;
        volume.um_to_voxel(cell_x, cell_y, cell_z, cx, cy, cz);

        // Small 6-8 um cell body
        const int32_t cr = 2;
        for (int32_t dz = -cr; dz <= cr; ++dz) {
            for (int32_t dy = -cr; dy <= cr; ++dy) {
                for (int32_t dx = -cr; dx <= cr; ++dx) {
                    const int32_t px = cx + dx;
                    const int32_t py = cy + dy;
                    const int32_t pz = cz + dz;
                    if (!volume.in_bounds(px, py, pz)) continue;

                    // Hyper-reflective atypical intraepithelial cell
                    VoxelSample s;
                    s.refractive_index = 1.48f;
                    s.scattering_coeff_mm = 70.0f;
                    s.anisotropy_g = 0.86f;
                    s.backscatter_efficiency = 0.14f;
                    s.classification = HistologyClass::SUPERFICIAL_PATHOLOGY;
                    volume.set_sample(px, py, pz, s);
                }
            }
        }
    }
}

} // namespace SurgicalCore::Simulation
