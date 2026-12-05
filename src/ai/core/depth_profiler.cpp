#include "depth_profiler.hpp"
#include <cmath>
#include <numbers>

namespace SurgicalCore::AI {

DepthProfiler::DepthProfiler(const ModelConfig& config)
    : config_(config) {}

bool DepthProfiler::compute_profile(
    const VoxelProbabilityMap& prob_map,
    DepthProfile& out_profile
) const {
    const uint32_t width = prob_map.width();
    const uint32_t height = prob_map.height();
    const uint32_t depth = prob_map.depth();
    const Vec3f pitch = prob_map.pitch_um();
    const float threshold = config_.probability_threshold;

    out_profile.max_invasion_depth_um = 0.0f;
    out_profile.deepest_point_um = {0.0f, 0.0f, 0.0f};
    out_profile.surface_layer_thickness_mean_um = config_.surface_layer_thickness_mean_um;
    out_profile.clock_sector_positive.fill(false);

    float deepest_z_um = 0.0f;
    double sum_x = 0.0;
    double sum_y = 0.0;
    size_t tumor_voxel_count = 0;

    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            for (uint32_t z = 0; z < depth; ++z) {
                const float p = prob_map.get_probability(x, y, z);
                if (p < threshold) continue;

                const auto cls = prob_map.get_classification(x, y, z);
                if (!is_malignant(cls)) continue;

                tumor_voxel_count++;
                sum_x += x;
                sum_y += y;

                const float z_um = z * pitch.z;
                if (z_um > deepest_z_um) {
                    deepest_z_um = z_um;
                    out_profile.deepest_point_um = {x * pitch.x, y * pitch.y, z_um};
                }
            }
        }
    }

    out_profile.max_invasion_depth_um = deepest_z_um;

    if (tumor_voxel_count == 0) {
        out_profile.cleared_margin_percentage = 100.0f;
        return true;
    }

    const float center_x = static_cast<float>(sum_x / tumor_voxel_count);
    const float center_y = static_cast<float>(sum_y / tumor_voxel_count);

    // Margin proximity threshold (within 5% of boundary edges)
    const float border_dist_x = width * 0.08f;
    const float border_dist_y = height * 0.08f;

    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            // Check if on border rim
            if (x < border_dist_x || x >= width - border_dist_x ||
                y < border_dist_y || y >= height - border_dist_y) {

                for (uint32_t z = 0; z < depth; ++z) {
                    if (prob_map.get_probability(x, y, z) >= threshold &&
                        is_malignant(prob_map.get_classification(x, y, z))) {

                        // Angle from center in radians: [-pi, pi]
                        float angle = std::atan2(static_cast<float>(y) - center_y,
                                                 static_cast<float>(x) - center_x);
                        // Map angle so 12 o'clock is North (+Y), 3 o'clock is East (+X)
                        // Standard math angle: 0 is East (+X), pi/2 is North (+Y)
                        float clock_rad = (std::numbers::pi_v<float> * 0.5f) - angle;
                        if (clock_rad < 0.0f) clock_rad += 2.0f * std::numbers::pi_v<float>;

                        // Map to 12 sectors [0, 11]
                        int sector = static_cast<int>(clock_rad / (2.0f * std::numbers::pi_v<float> / 12.0f)) % 12;
                        out_profile.clock_sector_positive[sector] = true;
                    }
                }
            }
        }
    }

    uint32_t positive_sectors = 0;
    for (bool pos : out_profile.clock_sector_positive) {
        if (pos) positive_sectors++;
    }
    out_profile.cleared_margin_percentage = (12.0f - static_cast<float>(positive_sectors)) * (100.0f / 12.0f);

    return true;
}

} // namespace SurgicalCore::AI
