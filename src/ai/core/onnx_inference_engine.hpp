#pragma once

#include "segmentation_interface.hpp"
#include "model_config.hpp"
#include "marching_cubes.hpp"
#include "depth_profiler.hpp"
#include "margin_clearance_calculator.hpp"

#include <memory>
#include <vector>
#include <string>
#include <atomic>

namespace SurgicalCore::AI {

class ONNXInferenceEngine : public ISegmentationEngine {
public:
    explicit ONNXInferenceEngine(const ModelConfig& config = {});
    ~ONNXInferenceEngine() override;

    // ISegmentationEngine Implementation
    bool configure(const ModelConfig& config) override;

    /// Zero-TOCTOU initialization directly from in-memory cryptographically verified ONNX bytes.
    bool initialize_from_verified_buffer(const uint8_t* data, size_t size);
    bool initialize_from_verified_buffer(std::shared_ptr<const std::vector<uint8_t>> verified_bytes);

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

    // Direct 2D B-Scan slice segmentation interface (single B-scan buffer)
    bool segment_bscan(
        const float* bscan_in,
        uint32_t width,
        uint32_t height,
        float* out_prob,
        TissueClass* out_classes = nullptr
    );

    // Diagnostics & Capability Queries
    [[nodiscard]] bool is_hardware_accelerated() const noexcept { return is_hardware_accelerated_; }
    [[nodiscard]] bool is_model_loaded() const noexcept { return is_model_loaded_; }
    [[nodiscard]] double get_last_inference_time_ms() const noexcept { return last_inference_time_ms_; }
    [[nodiscard]] const std::string& get_model_path() const noexcept { return config_.model_file_path; }

private:
    ModelConfig config_;
    SegmentationTelemetry telemetry_{};
    double last_inference_time_ms_{0.0};
    bool is_hardware_accelerated_{false};
    bool is_model_loaded_{false};

    // Submodules for 3D reconstruction and clinical metrics
    std::unique_ptr<MarchingCubesExtractor> mesh_extractor_;
    std::unique_ptr<DepthProfiler> depth_profiler_;
    std::unique_ptr<MarginClearanceCalculator> clearance_calc_;

    // PIMPL idiom for ONNX Runtime session to keep ONNX headers encapsulated
    struct Impl;
    std::unique_ptr<Impl> pimpl_;

    bool initialize_session();
    void infer_fallback_simd(
        const float* bscan_in,
        uint32_t width,
        uint32_t height,
        float* out_prob,
        TissueClass* out_classes
    );
};

} // namespace SurgicalCore::AI
