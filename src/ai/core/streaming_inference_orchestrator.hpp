#pragma once

#include "streaming_volume_buffer.hpp"
#include "streaming_margin_broadcaster.hpp"
#include "segmentation_interface.hpp"
#include "sliding_window_blender.hpp"
#include "marching_cubes.hpp"
#include "margin_clearance_calculator.hpp"

#include <thread>
#include <atomic>
#include <memory>
#include <chrono>

namespace SurgicalCore::AI {

struct StreamingOrchestratorConfig {
    uint32_t patch_width{64};
    uint32_t patch_depth{64};
    uint32_t patch_slices_y{64};
    uint32_t stride_y{32};
    bool kerf_ribbon_mode{false};
    float gaussian_sigma{0.125f};
    float margin_alert_threshold_um{20.0f};
    std::chrono::milliseconds worker_poll_timeout{20};
};

struct StreamingOrchestratorTelemetry {
    uint64_t total_patches_processed{0};
    uint64_t total_margin_evaluations{0};
    double mean_patch_inference_ms{0.0};
    double mean_mesh_extraction_ms{0.0};
    float current_processing_y{0.0f};
    bool is_worker_active{false};
};

class StreamingInferenceOrchestrator {
public:
    StreamingInferenceOrchestrator(
        StreamingVolumeBuffer& buffer,
        ISegmentationEngine& engine,
        StreamingMarginBroadcaster& broadcaster,
        const StreamingOrchestratorConfig& config = {});

    ~StreamingInferenceOrchestrator();

    // Start background processing thread
    bool start();

    // Stop background processing thread and join
    void stop();

    // Force flush any pending slices up to highest_y
    void flush();

    // Deterministic single-slab synchronous step (zero heap allocation, zero intermediate slab buffer)
    bool process_next_slab_sync(
        MarginMesh& out_mesh,
        MarginClearanceReport& out_report,
        double& out_infer_ms,
        double& out_mesh_ms
    );

    [[nodiscard]] bool is_running() const noexcept { return is_running_.load(); }
    [[nodiscard]] StreamingOrchestratorTelemetry get_telemetry() const;

private:
    void worker_loop();

    StreamingVolumeBuffer& buffer_;
    ISegmentationEngine& engine_;
    StreamingMarginBroadcaster& broadcaster_;
    StreamingOrchestratorConfig config_;

    std::atomic<bool> is_running_{false};
    std::atomic<bool> stop_requested_{false};
    std::thread worker_thread_;

    // Pre-allocated working memory (zero malloc/free jitter inside <20 ms real-time loop)
    std::unique_ptr<Reconstruction::SVOVolume> patch_volume_;
    VoxelProbabilityMap reusable_prob_map_;
    MarginMesh reusable_mesh_;
    std::unique_ptr<SlidingWindowBlender> blender_;
    std::unique_ptr<MarchingCubesExtractor> marching_cubes_;
    std::unique_ptr<MarginClearanceCalculator> clearance_calc_;

    std::atomic<uint32_t> current_y_{0};
    std::mutex slab_exec_mutex_;

    // Telemetry tracking
    mutable std::mutex telemetry_mutex_;
    uint64_t patches_processed_{0};
    uint64_t margin_evaluations_{0};
    double sum_inference_ms_{0.0};
    double sum_mesh_ms_{0.0};
};

} // namespace SurgicalCore::AI
