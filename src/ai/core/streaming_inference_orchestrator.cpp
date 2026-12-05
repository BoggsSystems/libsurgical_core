#include "streaming_inference_orchestrator.hpp"
#include <chrono>

namespace SurgicalCore::AI {

StreamingInferenceOrchestrator::StreamingInferenceOrchestrator(
    StreamingVolumeBuffer& buffer,
    ISegmentationEngine& engine,
    StreamingMarginBroadcaster& broadcaster,
    const StreamingOrchestratorConfig& config)
    : buffer_(buffer), engine_(engine), broadcaster_(broadcaster), config_(config) {

    size_t slab_elements = static_cast<size_t>(config_.patch_width) * config_.patch_depth * config_.patch_slices_y;
    slab_buffer_.assign(slab_elements, 0.0f);

    patch_volume_ = std::make_unique<Reconstruction::SVOVolume>(
        config_.patch_width, config_.patch_slices_y, config_.patch_depth);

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
    current_y_ = 0;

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

void StreamingInferenceOrchestrator::flush() {
    // Process remaining available slices
    while (buffer_.highest_y() >= current_y_ + config_.patch_slices_y - 1) {
        if (!buffer_.extract_slab(current_y_, config_.patch_slices_y, slab_buffer_.data(), slab_buffer_.size())) {
            break;
        }

        size_t slice_size = static_cast<size_t>(config_.patch_width) * config_.patch_depth;
        for (uint32_t y = 0; y < config_.patch_slices_y; ++y) {
            patch_volume_->insert_b_scan(y, slab_buffer_.data() + (y * slice_size), slice_size);
        }

        VoxelProbabilityMap prob_map{};
        engine_.segment_volume(*patch_volume_, prob_map);

        MarginMesh mesh{};
        marching_cubes_->extract_mesh(prob_map, mesh);

        MarginClearanceReport report{};
        float field_radius_um = (config_.patch_width / 2.0f) * patch_volume_->pitch_um().x;
        float deep_bed_margin_um = config_.patch_depth * patch_volume_->pitch_um().z;
        clearance_calc_->calculate_clearance(mesh, field_radius_um, deep_bed_margin_um, report);
        broadcaster_.broadcast_report(report);

        current_y_ += config_.stride_y;
    }
}

void StreamingInferenceOrchestrator::worker_loop() {
    while (!stop_requested_.load()) {
        // Check if a complete slab has been accumulated
        bool ready = buffer_.wait_for_slab(current_y_, config_.patch_slices_y, config_.worker_poll_timeout);

        if (stop_requested_.load() && !ready) {
            break;
        }

        if (buffer_.highest_y() >= current_y_ + config_.patch_slices_y - 1) {
            if (buffer_.extract_slab(current_y_, config_.patch_slices_y, slab_buffer_.data(), slab_buffer_.size())) {
                size_t slice_size = static_cast<size_t>(config_.patch_width) * config_.patch_depth;
                for (uint32_t y = 0; y < config_.patch_slices_y; ++y) {
                    patch_volume_->insert_b_scan(y, slab_buffer_.data() + (y * slice_size), slice_size);
                }

                auto t_infer_start = std::chrono::steady_clock::now();
                VoxelProbabilityMap prob_map{};
                engine_.segment_volume(*patch_volume_, prob_map);
                auto t_infer_end = std::chrono::steady_clock::now();

                auto t_mesh_start = std::chrono::steady_clock::now();
                MarginMesh mesh{};
                marching_cubes_->extract_mesh(prob_map, mesh);

                MarginClearanceReport report{};
                float field_radius_um = (config_.patch_width / 2.0f) * patch_volume_->pitch_um().x;
                float deep_bed_margin_um = config_.patch_depth * patch_volume_->pitch_um().z;
                clearance_calc_->calculate_clearance(mesh, field_radius_um, deep_bed_margin_um, report);
                auto t_mesh_end = std::chrono::steady_clock::now();

                broadcaster_.broadcast_report(report);

                double infer_ms = std::chrono::duration<double, std::milli>(t_infer_end - t_infer_start).count();
                double mesh_ms = std::chrono::duration<double, std::milli>(t_mesh_end - t_mesh_start).count();

                {
                    std::lock_guard<std::mutex> lock(telemetry_mutex_);
                    patches_processed_++;
                    margin_evaluations_++;
                    sum_inference_ms_ += infer_ms;
                    sum_mesh_ms_ += mesh_ms;
                }

                current_y_ += config_.stride_y;
            }
        }
    }
}

StreamingOrchestratorTelemetry StreamingInferenceOrchestrator::get_telemetry() const {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    StreamingOrchestratorTelemetry t{};
    t.total_patches_processed = patches_processed_;
    t.total_margin_evaluations = margin_evaluations_;
    t.current_processing_y = static_cast<float>(current_y_);
    t.is_worker_active = is_running_.load();
    if (patches_processed_ > 0) {
        t.mean_patch_inference_ms = sum_inference_ms_ / static_cast<double>(patches_processed_);
        t.mean_mesh_extraction_ms = sum_mesh_ms_ / static_cast<double>(patches_processed_);
    }
    return t;
}

} // namespace SurgicalCore::AI
