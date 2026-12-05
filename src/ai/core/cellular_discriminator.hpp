#pragma once

#include "segmentation_types.hpp"
#include "model_config.hpp"
#include "svo_volume.hpp"

namespace SurgicalCore::AI {

struct CellularFeatures {
    float reflectivity_db{0.0f};
    float gradient_magnitude{0.0f};
    float local_variance{0.0f};
    float boundary_polarity_score{0.0f};
    float cleft_halo_score{0.0f};
    bool connected_to_surface_layer{false};
};

class CellularDiscriminator {
public:
    explicit CellularDiscriminator(const ModelConfig& config = {});

    // Analyzes a voxel and its 3D neighborhood, returning classified tissue type and tumor probability
    [[nodiscard]] std::pair<float, TissueClass> classify_voxel(
        const Reconstruction::SVOVolume& volume,
        uint32_t x,
        uint32_t y,
        uint32_t z
    ) const;

private:
    ModelConfig config_;

    [[nodiscard]] CellularFeatures extract_features(
        const Reconstruction::SVOVolume& volume,
        uint32_t x,
        uint32_t y,
        uint32_t z
    ) const;
};

} // namespace SurgicalCore::AI
