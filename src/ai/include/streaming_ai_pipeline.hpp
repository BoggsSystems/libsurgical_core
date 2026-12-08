#pragma once

#include "segmentation_interface.hpp"
#include "model_config.hpp"
#include "streaming_volume_buffer.hpp"
#include "streaming_margin_broadcaster.hpp"
#include "streaming_inference_orchestrator.hpp"

#include <memory>
#include <functional>

namespace SurgicalCore::AI {

struct StreamingPipelineConfig {
    ModelConfig model_config{};
    uint32_t buffer_capacity_y{256};
    uint32_t patch_width{64};
    uint32_t patch_depth{64};
    uint32_t patch_slices_y{64};
    uint32_t stride_y{32};
    bool kerf_ribbon_mode{false};       // Point-scanned OCT micro-stride mode (< 20 ms photon wait)
    uint32_t kerf_ribbon_stride_y{4};   // 4-slice kerf ribbon stride (2.56 ms @ 200 kHz VCSEL, 0.32 ms @ 1.6 MHz)
    float amber_alert_threshold_um{20.0f};
};

struct StreamingPipelineTelemetry {
    StreamingBufferTelemetry buffer_telemetry{};
    StreamingOrchestratorTelemetry orchestrator_telemetry{};
    StreamingMarginTelemetry margin_telemetry{};
    SegmentationTelemetry engine_telemetry{};
    double glass_to_margin_latency_ms{0.0};
    bool is_pipeline_active{false};
};

class StreamingAIPipeline {
public:
    explicit StreamingAIPipeline(const StreamingPipelineConfig& config = {});
    ~StreamingAIPipeline();

    // Configure pipeline and instantiate inference engine
    bool initialize();

    // Start background streaming inference thread
    bool start();

    // Ingest a reconstructed 2D B-scan slice from hardware/reconstructor
    bool push_b_scan(uint32_t y_index, const float* slice_data, size_t count, uint64_t timestamp_ns = 0);

    // Register callback for real-time margin alerts
    void register_margin_listener(MarginAlertCallback callback);

    // Stop streaming worker thread
    void stop();

    // Flush any pending slabs
    void flush();

    // Deterministic single-slab synchronous step for hard real-time (< 20 ms) closed-loop controllers
    bool process_next_slab_sync(
        MarginMesh& out_mesh,
        MarginClearanceReport& out_report,
        double& out_infer_ms,
        double& out_mesh_ms
    );

    // Reset buffer and telemetry
    void reset();

    [[nodiscard]] bool is_active() const noexcept;
    [[nodiscard]] bool is_neural_weights_loaded() const noexcept;
    [[nodiscard]] StreamingPipelineTelemetry get_telemetry() const;
    [[nodiscard]] const StreamingPipelineConfig& config() const noexcept { return config_; }

private:
    StreamingPipelineConfig config_;
    std::unique_ptr<StreamingVolumeBuffer> buffer_;
    std::unique_ptr<ISegmentationEngine> engine_;
    std::unique_ptr<StreamingMarginBroadcaster> broadcaster_;
    std::unique_ptr<StreamingInferenceOrchestrator> orchestrator_;
    std::vector<MarginAlertCallback> pending_listeners_;

    std::atomic<bool> is_initialized_{false};
};

} // namespace SurgicalCore::AI
