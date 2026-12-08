#include "streaming_inference_orchestrator.hpp"
#include <chrono>

namespace SurgicalCore::AI {

StreamingInferenceOrchestrator::StreamingInferenceOrchestrator(
    StreamingVolumeBuffer& buffer,
    ISegmentationEngine& engine,
    StreamingMarginBroadcaster& broadcaster,
    const StreamingOrchestratorConfig& config)
    : buffer_(buffer), engine_(engine), broadcaster_(broadcaster), config_(config) {

    patch_volume_ = std::make_unique<Reconstruction::SVOVolume>(
        config_.patch_width, config_.patch_slices_y, config_.patch_depth);
    reusable_prob_map_.reset_dimensions(
        config_.patch_width, config_.patch_slices_y, config_.patch_depth,
        Vec3f{patch_volume_->pitch_um().x, patch_volume_->pitch_um().y, patch_volume_->pitch_um().z});
    reusable_mesh_.vertices.reserve(4096);
    reusable_mesh_.indices.reserve(12288);

    ModelConfig w_cfg{};
    w_cfg.window_size_x = config_.patch_width;
    w_cfg.window_size_y = config_.patch_slices_y;
    w_cfg.window_size_z = config_.patch_depth;
    w_cfg.stride_x = config_.patch_width;
    w_cfg.stride_y = config_.stride_y;
    w_cfg.stride_z = config_.patch_depth;
    w_cfg.gaussian_sigma = config_.gaussian_sigma;
    blender_ = std::make_unique<SlidingWindowBlender>(w_cfg);

    marching_cubes_ = std::make_unique<MarchingCubesExtractor>(0.50f);

    ModelConfig c_cfg{};
    c_cfg.safety_buffer_margin_um = config_.margin_alert_threshold_um;
    clearance_calc_ = std::make_unique<MarginClearanceCalculator>(c_cfg);
}

StreamingInferenceOrchestrator::~StreamingInferenceOrchestrator() {
    stop();
}

bool StreamingInferenceOrchestrator::start() {
    if (is_running_.load()) {
        return true;
    }

    stop_requested_.store(false);
    is_running_.store(true);
    current_y_.store(0U, std::memory_order_release);

    worker_thread_ = std::thread([this]() {
        worker_loop();
    });

    return true;
}

void StreamingInferenceOrchestrator::stop() {
    if (!is_running_.load()) {
        return;
    }

    stop_requested_.store(true);
    buffer_.notify_shutdown();

    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }

    is_running_.store(false);
}

bool StreamingInferenceOrchestrator::process_next_slab_sync(
    MarginMesh& out_mesh,
    MarginClearanceReport& out_report,
    double& out_infer_ms,
    double& out_mesh_ms
) {
    std::lock_guard<std::mutex> exec_lock(slab_exec_mutex_);
    const uint32_t step_stride = std::max(1u, config_.stride_y);
    const uint32_t cur_y = current_y_.load(std::memory_order_acquire);
    if (buffer_.highest_y() < cur_y + config_.patch_slices_y - 1) {
        return false;
    }

    // Extract contiguous 3D slab directly into patch_volume_ storage (zero intermediate buffer or slice loop)
    if (!buffer_.extract_slab(cur_y, config_.patch_slices_y,
                              patch_volume_->data(), patch_volume_->total_voxels())) {
        return false;
    }

    const auto t_infer_start = std::chrono::steady_clock::now();
    engine_.segment_volume(*patch_volume_, reusable_prob_map_);
    const auto t_infer_end = std::chrono::steady_clock::now();

    const auto t_mesh_start = std::chrono::steady_clock::now();
    out_mesh.clear();
    marching_cubes_->extract_mesh(reusable_prob_map_, out_mesh);

    out_report = MarginClearanceReport{};
    const float field_radius_um = (config_.patch_width / 2.0f) * patch_volume_->pitch_um().x;
    const float deep_bed_margin_um = config_.patch_depth * patch_volume_->pitch_um().z;
    clearance_calc_->calculate_clearance(out_mesh, field_radius_um, deep_bed_margin_um, out_report);
    const auto t_mesh_end = std::chrono::steady_clock::now();

    broadcaster_.broadcast_report(out_report);

    out_infer_ms = std::chrono::duration<double, std::milli>(t_infer_end - t_infer_start).count();
    out_mesh_ms = std::chrono::duration<double, std::milli>(t_mesh_end - t_mesh_start).count();

    {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        patches_processed_++;
        margin_evaluations_++;
        sum_inference_ms_ += out_infer_ms;
        sum_mesh_ms_ += out_mesh_ms;
    }

    current_y_.store(cur_y + step_stride, std::memory_order_release);
    return true;
}

void StreamingInferenceOrchestrator::flush() {
    MarginMesh flush_mesh;
    flush_mesh.vertices.reserve(4096);
    flush_mesh.indices.reserve(12288);
    MarginClearanceReport report{};
    double infer_ms = 0.0;
    double mesh_ms = 0.0;
    while (process_next_slab_sync(flush_mesh, report, infer_ms, mesh_ms)) {
    }
}

void StreamingInferenceOrchestrator::worker_loop() {
    MarginClearanceReport report{};
    double infer_ms = 0.0;
    double mesh_ms = 0.0;

    while (!stop_requested_.load()) {
        const uint32_t wait_y = current_y_.load(std::memory_order_acquire);
        bool ready = buffer_.wait_for_slab(wait_y, config_.patch_slices_y, config_.worker_poll_timeout);

        if (stop_requested_.load() && !ready) {
            break;
        }

        while (process_next_slab_sync(reusable_mesh_, report, infer_ms, mesh_ms)) {
            if (stop_requested_.load()) break;
        }
    }
}

StreamingOrchestratorTelemetry StreamingInferenceOrchestrator::get_telemetry() const {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    StreamingOrchestratorTelemetry t{};
    t.total_patches_processed = patches_processed_;
    t.total_margin_evaluations = margin_evaluations_;
    t.current_processing_y = static_cast<float>(current_y_.load(std::memory_order_acquire));
    t.is_worker_active = is_running_.load();
    if (patches_processed_ > 0) {
        t.mean_patch_inference_ms = sum_inference_ms_ / static_cast<double>(patches_processed_);
        t.mean_mesh_extraction_ms = sum_mesh_ms_ / static_cast<double>(patches_processed_);
    }
    return t;
}

} // namespace SurgicalCore::AI
