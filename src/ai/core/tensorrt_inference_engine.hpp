#pragma once

#include "segmentation_interface.hpp"
#include "model_config.hpp"
#include "sliding_window_blender.hpp"
#include "marching_cubes.hpp"
#include "depth_profiler.hpp"
#include "margin_clearance_calculator.hpp"
#include <memory>
#include <vector>

namespace SurgicalCore::AI {

class TensorRTInferenceEngine : public ISegmentationEngine {
public:
    explicit TensorRTInferenceEngine(const ModelConfig& config = {});
    ~TensorRTInferenceEngine() override;

    bool configure(const ModelConfig& config) override;
    bool segment_volume(const Reconstruction::SVOVolume& volume, VoxelProbabilityMap& out_map) override;
    bool extract_margin_mesh(const VoxelProbabilityMap& map, MarginMesh& out_mesh) override;
    bool calculate_depth_profile(const VoxelProbabilityMap& map, DepthProfile& out_profile) override;

    bool calculate_uncertainty_map(
        const Reconstruction::SVOVolume& volume,
        const VoxelProbabilityMap& map,
        UncertaintyMap& out_uncertainty
    ) override;

    bool calculate_margin_clearance(
        const MarginMesh& mesh,
        MarginClearanceReport& out_report
    ) override;

    [[nodiscard]] SegmentationTelemetry get_telemetry() const override;

    // Checks whether active execution backend is hardware CUDA/TensorRT
    [[nodiscard]] bool is_hardware_accelerated() const noexcept { return is_hardware_accelerated_; }
    [[nodiscard]] bool is_cuda_graph_captured() const noexcept;
    [[nodiscard]] float last_inference_latency_ms() const noexcept;

private:
    struct CudaImpl;
    std::unique_ptr<CudaImpl> cuda_impl_;

    ModelConfig config_;
    SegmentationTelemetry telemetry_{};
    bool is_hardware_accelerated_{false};

    std::unique_ptr<SlidingWindowBlender> blender_;
    std::unique_ptr<MarchingCubesExtractor> mesh_extractor_;
    std::unique_ptr<DepthProfiler> depth_profiler_;
    std::unique_ptr<MarginClearanceCalculator> clearance_calc_;

    // Pre-allocated scratch buffers eliminating per-patch heap allocations in <20 ms loop
    std::vector<float> scratch_probs_;
    std::vector<TissueClass> scratch_classes_;
    std::vector<float> axial_expected_atten_;
    std::vector<float> axial_depth_weight_;

    bool initialize_backend();
    void infer_patch_into_buffers(
        const Reconstruction::SVOVolume& volume,
        uint32_t origin_x, uint32_t origin_y, uint32_t origin_z,
        float* out_probs,
        TissueClass* out_classes
    );
    void infer_patch_neural(
        const Reconstruction::SVOVolume& volume,
        uint32_t origin_x, uint32_t origin_y, uint32_t origin_z,
        std::vector<float>& patch_probs,
        std::vector<TissueClass>& patch_classes
    );
};

} // namespace SurgicalCore::AI
