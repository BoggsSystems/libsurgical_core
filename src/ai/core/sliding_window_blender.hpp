#pragma once

#include "segmentation_types.hpp"
#include "model_config.hpp"
#include <vector>
#include <functional>

namespace SurgicalCore::AI {

struct PatchOrigin {
    uint32_t x{0};
    uint32_t y{0};
    uint32_t z{0};
};

class SlidingWindowBlender {
public:
    explicit SlidingWindowBlender(const ModelConfig& config = {});

    // Initializes accumulation buffers for volume dimensions
    void initialize(uint32_t volume_width, uint32_t volume_height, uint32_t volume_depth, Vec3f pitch = {1.2f, 1.2f, 1.2f});

    // Calculates all patch origins required to cover the volume
    [[nodiscard]] std::vector<PatchOrigin> calculate_patch_origins() const;

    // Accumulates an inferred patch with Gaussian weighting
    void accumulate_patch(
        uint32_t origin_x, uint32_t origin_y, uint32_t origin_z,
        const float* patch_probs,
        const TissueClass* patch_classes
    );

    // Normalizes accumulated weights and outputs final VoxelProbabilityMap
    bool finalize(VoxelProbabilityMap& out_map) const;

    // Get the precomputed Gaussian weight kernel for a patch
    [[nodiscard]] const std::vector<float>& gaussian_kernel() const noexcept { return gaussian_weights_; }

private:
    ModelConfig config_;
    uint32_t vol_w_{0};
    uint32_t vol_h_{0};
    uint32_t vol_d_{0};
    Vec3f pitch_um_{1.2f, 1.2f, 1.2f};

    std::vector<float> gaussian_weights_; // size = window_x * window_y * window_z
    std::vector<float> prob_accumulator_;
    std::vector<float> weight_accumulator_;
    std::vector<TissueClass> dominant_class_;

    void precompute_gaussian_kernel();
};

} // namespace SurgicalCore::AI
