#include "margin_clearance_calculator.hpp"
#include <cmath>
#include <limits>
#include <algorithm>

namespace SurgicalCore::AI {

MarginClearanceCalculator::MarginClearanceCalculator(const ModelConfig& config)
    : config_(config) {}

uint32_t MarginClearanceCalculator::angle_to_clock_sector(float angle_rad) noexcept {
    // Standard polar angle: 0 = East (+X), pi/2 = North (+Y)
    // Clock: 12:00 = North (+Y), 3:00 = East (+X), 6:00 = South (-Y), 9:00 = West (-X)
    // Clock angle = pi/2 - polar angle
    float clock_rad = (3.1415926535f * 0.5f) - angle_rad;
    while (clock_rad < 0.0f) clock_rad += 2.0f * 3.1415926535f;
    while (clock_rad >= 2.0f * 3.1415926535f) clock_rad -= 2.0f * 3.1415926535f;

    // Convert to hours [0, 12)
    float hour = clock_rad * (6.0f / 3.1415926535f);
    // Round to nearest sector [1, 12]
    int sector = static_cast<int>(std::round(hour));
    if (sector == 0) sector = 12;
    if (sector > 12) sector = 12;
    return static_cast<uint32_t>(sector);
}

bool MarginClearanceCalculator::calculate_clearance(
    const MarginMesh& tumor_mesh,
    float field_radius_um,
    float deep_bed_margin_um,
    MarginClearanceReport& out_report
) const {
    out_report.overall_min_clearance_um = std::numeric_limits<float>::max();
    out_report.closest_tumor_point_um = {0.0f, 0.0f, 0.0f};
    out_report.closest_margin_point_um = {0.0f, 0.0f, 0.0f};
    out_report.is_margin_cleared = true;
    out_report.sector_clearance_um.fill(field_radius_um);
    out_report.sector_cleared.fill(true);
    out_report.sector_amber_warning.fill(false);
    out_report.ambiguous_margin_voxels = 0;

    if (tumor_mesh.vertices.empty()) {
        out_report.overall_min_clearance_um = field_radius_um;
        return true;
    }

    // Centroid of bounding box in XY
    const float center_x = 0.5f * (tumor_mesh.bounds.min.x + tumor_mesh.bounds.max.x);
    const float center_y = 0.5f * (tumor_mesh.bounds.min.y + tumor_mesh.bounds.max.y);

    const float safety_threshold = config_.safety_buffer_margin_um;
    const float amber_threshold = 0.5f * safety_threshold;

    for (const auto& v : tumor_mesh.vertices) {
        const float dx = v.pos.x - center_x;
        const float dy = v.pos.y - center_y;
        const float r = std::sqrt(dx * dx + dy * dy);

        // Lateral distance to perimeter
        const float lateral_clearance = std::max(0.0f, field_radius_um - r);

        // Deep distance to excision floor
        const float deep_clearance = std::max(0.0f, deep_bed_margin_um - v.pos.z);

        // Overall 3D clearance for this vertex
        const float v_clearance = std::min(lateral_clearance, deep_clearance);

        // Clock sector determination (1 to 12)
        const float theta = std::atan2(dy, dx);
        const uint32_t sector = angle_to_clock_sector(theta);
        const size_t sec_idx = (sector >= 1 && sector <= 12) ? (sector - 1) : 0;

        out_report.sector_clearance_um[sec_idx] = std::min(out_report.sector_clearance_um[sec_idx], v_clearance);

        if (v_clearance < out_report.overall_min_clearance_um) {
            out_report.overall_min_clearance_um = v_clearance;
            out_report.closest_tumor_point_um = v.pos;

            if (lateral_clearance < deep_clearance) {
                // Nearest point is on lateral circle
                const float scale = (r > 1e-4f) ? (field_radius_um / r) : 1.0f;
                out_report.closest_margin_point_um = {center_x + dx * scale, center_y + dy * scale, v.pos.z};
            } else {
                // Nearest point is on deep bed
                out_report.closest_margin_point_um = {v.pos.x, v.pos.y, deep_bed_margin_um};
            }
        }
    }

    // Determine sector pass/warning flags
    for (size_t s = 0; s < 12; ++s) {
        const float c = out_report.sector_clearance_um[s];
        if (c < safety_threshold) {
            out_report.sector_cleared[s] = false;
            out_report.is_margin_cleared = false;
        }
        if (c < amber_threshold) {
            out_report.sector_amber_warning[s] = true;
        }
    }

    return true;
}

bool MarginClearanceCalculator::compute_uncertainty_map(
    const VoxelProbabilityMap& prob_map,
    UncertaintyMap& out_uncertainty
) const {
    const uint32_t w = prob_map.width();
    const uint32_t h = prob_map.height();
    const uint32_t d = prob_map.depth();

    out_uncertainty = UncertaintyMap(w, h, d, prob_map.pitch_um());

    const size_t total = prob_map.total_voxels();
    const float* probs = prob_map.probabilities();

    for (size_t i = 0; i < total; ++i) {
        const float p = std::clamp(probs[i], 1e-7f, 1.0f - 1e-7f);

        // Shannon binary entropy in bits: H(p) = - [p log2(p) + (1-p) log2(1-p)]
        // H(0.5) = 1.0 (maximum uncertainty)
        // H(0.0) = H(1.0) = 0.0 (certainty)
        const float h_entropy = -(p * std::log2(p) + (1.0f - p) * std::log2(1.0f - p));

        // Epistemic variance
        const float variance = p * (1.0f - p);

        const uint32_t x = static_cast<uint32_t>(i % w);
        const size_t rem = i / w;
        const uint32_t z = static_cast<uint32_t>(rem % d);
        const uint32_t y = static_cast<uint32_t>(rem / d);

        out_uncertainty.set_uncertainty(x, y, z, h_entropy, variance);
    }

    return true;
}

} // namespace SurgicalCore::AI
