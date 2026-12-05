#pragma once

#include "segmentation_types.hpp"
#include "model_config.hpp"

namespace SurgicalCore::AI {

class DepthProfiler {
public:
    explicit DepthProfiler(const ModelConfig& config = {});

    bool compute_profile(
        const VoxelProbabilityMap& prob_map,
        DepthProfile& out_profile
    ) const;

private:
    ModelConfig config_;
};

} // namespace SurgicalCore::AI
