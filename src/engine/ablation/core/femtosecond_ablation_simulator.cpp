#include "femtosecond_ablation_simulator.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Ablation {

float FemtosecondAblationSimulator::compute_ablation_radius_um(const LaserParams& laser) noexcept {
    // Spot radius w0 in cm
    float w0_cm = laser.spot_radius_um * 1e-4f;
    float energy_j = laser.pulse_energy_uj * 1e-6f;

    // Peak fluence F0 = 2 * Ep / (pi * w0^2) in J/cm^2
    float f0 = (2.0f * energy_j) / (3.14159265f * w0_cm * w0_cm);

    if (f0 <= laser.threshold_fluence_j_cm2) {
        return 0.0f; // Sub-threshold: no photodisruption occurs
    }

    // Ablation radius r = w0 * sqrt( 0.5 * ln(F0 / Fth) )
    float ratio = f0 / laser.threshold_fluence_j_cm2;
    float r_um = laser.spot_radius_um * std::sqrt(0.5f * std::log(ratio));
    return std::max(r_um, laser.spot_radius_um * 0.5f);
}

bool FemtosecondAblationSimulator::execute_ablation(
    const std::vector<GalvoTrajectoryPoint>& trajectory,
    const LaserParams& laser,
    SurgicalCore::Reconstruction::SVOVolume& volume,
    AblationCrater& out_crater) {
    if (trajectory.empty()) {
        return false;
    }

    out_crater = AblationCrater{};
    float r_abl_um = compute_ablation_radius_um(laser);
    if (r_abl_um <= 0.0f) {
        return false; // Sub-threshold laser energy
    }

    const auto pitch = volume.pitch_um();
    const float voxel_vol_mm3 = (pitch.x * 1e-3f) * (pitch.y * 1e-3f) * (pitch.z * 1e-3f);
    int r_vox_x = std::max(1, static_cast<int>(std::ceil(r_abl_um / pitch.x)));
    int r_vox_y = std::max(1, static_cast<int>(std::ceil(r_abl_um / pitch.y)));
    int z_depth_vox = std::max(1, static_cast<int>(std::ceil(laser.penetration_depth_per_pulse_um / pitch.z)));

    uint64_t total_vaporized = 0;
    float max_depth_seen_um = 0.0f;
    uint64_t active_pulses = 0;

    for (const auto& pt : trajectory) {
        if (!pt.laser_gate_open) continue;
        active_pulses++;

        // Convert target position (in mm) to volume space (in um)
        // If coordinate system is centered or offset, wrap into local volume coordinates
        float pos_x_um = std::fmod(std::abs(pt.target_mm.x * 1000.0f), volume.width() * pitch.x);
        float pos_y_um = std::fmod(std::abs(pt.target_mm.y * 1000.0f), volume.height() * pitch.y);
        float pos_z_um = std::clamp(pt.target_mm.z * 1000.0f, 0.0f, volume.depth() * pitch.z);

        int cx = static_cast<int>(pos_x_um / pitch.x);
        int cy = static_cast<int>(pos_y_um / pitch.y);
        int cz = static_cast<int>(pos_z_um / pitch.z);

        max_depth_seen_um = std::max(max_depth_seen_um, pos_z_um);

        // Vaporize tissue within Gaussian laser photodisruption spot
        for (int dy = -r_vox_y; dy <= r_vox_y; ++dy) {
            for (int dx = -r_vox_x; dx <= r_vox_x; ++dx) {
                float dist_sq = (dx * pitch.x) * (dx * pitch.x) + (dy * pitch.y) * (dy * pitch.y);
                if (dist_sq <= r_abl_um * r_abl_um) {
                    for (int dz = 0; dz <= z_depth_vox; ++dz) {
                        int vx = cx + dx;
                        int vy = cy + dy;
                        int vz = cz + dz;

                        if (volume.in_bounds(vx, vy, vz)) {
                            float prev_db = volume.get_voxel(vx, vy, vz);
                            if (prev_db > 22.0f) { // Biological tissue
                                // Cold vaporization: instant conversion to background air (20 dB)
                                volume.set_voxel(vx, vy, vz, 20.0f);
                                total_vaporized++;
                            }
                        }
                    }
                }
            }
        }
    }

    out_crater.center_mm = trajectory.front().target_mm;
    out_crater.radius_mm = r_abl_um * 1e-3f;
    out_crater.max_depth_um = max_depth_seen_um;
    out_crater.vaporized_voxels_count = total_vaporized;
    out_crater.evacuated_volume_mm3 = static_cast<float>(total_vaporized) * voxel_vol_mm3;
    out_crater.total_optical_energy_delivered_j = static_cast<float>(active_pulses) * (laser.pulse_energy_uj * 1e-6f);

    return total_vaporized > 0;
}

} // namespace SurgicalCore::Ablation
