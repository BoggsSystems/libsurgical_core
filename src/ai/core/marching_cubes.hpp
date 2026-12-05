#pragma once

#include "segmentation_types.hpp"
#include "model_config.hpp"
#include <vector>

namespace SurgicalCore::AI {

class MarchingCubesExtractor {
public:
    explicit MarchingCubesExtractor(float iso_threshold = 0.50f);

    bool extract_mesh(
        const VoxelProbabilityMap& prob_map,
        MarginMesh& out_mesh
    ) const;

    void set_iso_threshold(float threshold) noexcept { iso_threshold_ = threshold; }
    [[nodiscard]] float iso_threshold() const noexcept { return iso_threshold_; }

private:
    float iso_threshold_{0.50f};

    static Vec3f interpolate_edge(
        const Vec3f& p1, const Vec3f& p2,
        float v1, float v2, float iso
    ) noexcept;

    static Vec3f compute_gradient_normal(
        const VoxelProbabilityMap& prob_map,
        int32_t x, int32_t y, int32_t z
    ) noexcept;
};

} // namespace SurgicalCore::AI
