#pragma once

#include "segmentation_types.hpp"
#include "model_config.hpp"

namespace SurgicalCore::AI {

class MarginMeshExtractor {
public:
    explicit MarginMeshExtractor(const ModelConfig& config = {});

    bool extract_iso_surface(
        const VoxelProbabilityMap& prob_map,
        MarginMesh& out_mesh
    ) const;

private:
    ModelConfig config_;
};

} // namespace SurgicalCore::AI
