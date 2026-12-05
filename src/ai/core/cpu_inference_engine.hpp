#pragma once

#include "segmentation_interface.hpp"
#include "cellular_discriminator.hpp"
#include "margin_mesh_extractor.hpp"
#include "depth_profiler.hpp"

#include <memory>
#include <chrono>

namespace SurgicalCore::AI {

class CPUInferenceEngine : public ISegmentationEngine {
public:
    CPUInferenceEngine();
    explicit CPUInferenceEngine(const ModelConfig& config);

    bool configure(const ModelConfig& config) override;
    bool segment_volume(const Reconstruction::SVOVolume& volume, VoxelProbabilityMap& out_map) override;
    bool extract_margin_mesh(const VoxelProbabilityMap& map, MarginMesh& out_mesh) override;
    bool calculate_depth_profile(const VoxelProbabilityMap& map, DepthProfile& out_profile) override;

    [[nodiscard]] SegmentationTelemetry get_telemetry() const override { return telemetry_; }

private:
    ModelConfig config_;
    bool configured_{false};

    std::unique_ptr<CellularDiscriminator> discriminator_;
    std::unique_ptr<MarginMeshExtractor> mesh_extractor_;
    std::unique_ptr<DepthProfiler> depth_profiler_;

    SegmentationTelemetry telemetry_;
};

} // namespace SurgicalCore::AI
