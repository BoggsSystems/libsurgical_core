#pragma once

#include "segmentation_types.hpp"
#include "model_config.hpp"
#include <array>

namespace SurgicalCore::AI {

class MarginClearanceCalculator {
public:
    explicit MarginClearanceCalculator(const ModelConfig& config = {});

    // Computes 3D Euclidean clearance vector and 12-sector clock audit from tumor isosurface
    bool calculate_clearance(
        const MarginMesh& tumor_mesh,
        float field_radius_um,
        float deep_bed_margin_um,
        MarginClearanceReport& out_report
    ) const;

    // Computes Shannon entropy and epistemic variance across probability map
    bool compute_uncertainty_map(
        const VoxelProbabilityMap& prob_map,
        UncertaintyMap& out_uncertainty
    ) const;

    // Helper to map 2D angle (radians) to circumferential surgical clock sector (1 to 12)
    [[nodiscard]] static uint32_t angle_to_clock_sector(float angle_rad) noexcept;

private:
    ModelConfig config_;
};

} // namespace SurgicalCore::AI
