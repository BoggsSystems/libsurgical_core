#pragma once

#include "segmentation_types.hpp"
#include "model_config.hpp"
#include "svo_volume.hpp"

namespace SurgicalCore::AI {

struct SegmentationTelemetry {
    double inference_time_ms{0.0};
    uint64_t total_voxels_classified{0};
    uint64_t tumor_voxels_detected{0};
    uint64_t mimic_voxels_rejected{0};
    float dice_score{0.0f};
};

class ISegmentationEngine {
public:
    virtual ~ISegmentationEngine() = default;

    virtual bool configure(const ModelConfig& config) = 0;
    virtual bool segment_volume(const Reconstruction::SVOVolume& volume, VoxelProbabilityMap& out_map) = 0;
    virtual bool extract_margin_mesh(const VoxelProbabilityMap& map, MarginMesh& out_mesh) = 0;
    virtual bool calculate_depth_profile(const VoxelProbabilityMap& map, DepthProfile& out_profile) = 0;
    virtual bool calculate_uncertainty_map(const Reconstruction::SVOVolume& volume, const VoxelProbabilityMap& map, UncertaintyMap& out_uncertainty) {
        (void)volume; (void)map; (void)out_uncertainty;
        return false;
    }
    virtual bool calculate_margin_clearance(const MarginMesh& mesh, MarginClearanceReport& out_report) {
        (void)mesh; (void)out_report;
        return false;
    }

    [[nodiscard]] virtual SegmentationTelemetry get_telemetry() const = 0;
};

} // namespace SurgicalCore::AI
