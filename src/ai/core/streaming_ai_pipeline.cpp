#include "streaming_ai_pipeline.hpp"
#include "ai_factory.hpp"
#include "onnx_inference_engine.hpp"
#include "tensorrt_inference_engine.hpp"

namespace SurgicalCore::AI {

StreamingAIPipeline::StreamingAIPipeline(const StreamingPipelineConfig& config)
    : config_(config) {}

StreamingAIPipeline::~StreamingAIPipeline() {
    stop();
}

bool StreamingAIPipeline::initialize() {
    buffer_ = std::make_unique<StreamingVolumeBuffer>(
        config_.patch_width, config_.patch_depth, config_.buffer_capacity_y);

    engine_ = AIFactory::create_engine(config_.model_config);
    if (!engine_ || !engine_->configure(config_.model_config)) {
        return false;
    }

    broadcaster_ = std::make_unique<StreamingMarginBroadcaster>(config_.amber_alert_threshold_um);
    for (auto& l : pending_listeners_) {
        broadcaster_->register_listener(std::move(l));
    }
    pending_listeners_.clear();

    StreamingOrchestratorConfig orch_cfg{};
    orch_cfg.patch_width = config_.patch_width;
    orch_cfg.patch_depth = config_.patch_depth;
    orch_cfg.patch_slices_y = config_.patch_slices_y;
    orch_cfg.stride_y = config_.kerf_ribbon_mode ? config_.kerf_ribbon_stride_y : config_.stride_y;
    orch_cfg.kerf_ribbon_mode = config_.kerf_ribbon_mode;
    orch_cfg.gaussian_sigma = config_.model_config.gaussian_sigma;
    orch_cfg.margin_alert_threshold_um = config_.amber_alert_threshold_um;

    orchestrator_ = std::make_unique<StreamingInferenceOrchestrator>(
        *buffer_, *engine_, *broadcaster_, orch_cfg);

    is_initialized_.store(true);
    return true;
}

bool StreamingAIPipeline::start() {
    if (!is_initialized_.load()) {
        if (!initialize()) {
            return false;
        }
    }
    return orchestrator_ ? orchestrator_->start() : false;
}

bool StreamingAIPipeline::push_b_scan(uint32_t y_index, const float* slice_data, size_t count, uint64_t timestamp_ns) {
    if (!buffer_ || !is_initialized_.load()) {
        return false;
    }
    return buffer_->push_b_scan(y_index, slice_data, count, timestamp_ns);
}

void StreamingAIPipeline::register_margin_listener(MarginAlertCallback callback) {
    if (broadcaster_) {
        broadcaster_->register_listener(std::move(callback));
    } else {
        pending_listeners_.push_back(std::move(callback));
    }
}

void StreamingAIPipeline::stop() {
    if (orchestrator_) {
        orchestrator_->stop();
    }
    if (buffer_) {
        buffer_->notify_shutdown();
    }
}

void StreamingAIPipeline::flush() {
    if (orchestrator_) {
        orchestrator_->flush();
    }
}

bool StreamingAIPipeline::process_next_slab_sync(
    MarginMesh& out_mesh,
    MarginClearanceReport& out_report,
    double& out_infer_ms,
    double& out_mesh_ms
) {
    if (!is_initialized_.load()) {
        if (!initialize()) {
            return false;
        }
    }
    return orchestrator_
        ? orchestrator_->process_next_slab_sync(out_mesh, out_report, out_infer_ms, out_mesh_ms)
        : false;
}

void StreamingAIPipeline::reset() {
    stop();
    if (buffer_) {
        buffer_->reset();
    }
    if (broadcaster_) {
        broadcaster_->clear_listeners();
    }
}

bool StreamingAIPipeline::is_active() const noexcept {
    return orchestrator_ && orchestrator_->is_running();
}

bool StreamingAIPipeline::is_neural_weights_loaded() const noexcept {
    if (!engine_) return false;
    if (const auto* onnx = dynamic_cast<const ONNXInferenceEngine*>(engine_.get())) {
        return onnx->is_model_loaded() && onnx->is_hardware_accelerated();
    }
    if (const auto* trt = dynamic_cast<const TensorRTInferenceEngine*>(engine_.get())) {
        return trt->is_hardware_accelerated();
    }
    return false;
}

StreamingPipelineTelemetry StreamingAIPipeline::get_telemetry() const {
    StreamingPipelineTelemetry t{};
    if (buffer_) {
        t.buffer_telemetry = buffer_->get_telemetry();
    }
    if (orchestrator_) {
        t.orchestrator_telemetry = orchestrator_->get_telemetry();
    }
    if (broadcaster_) {
        t.margin_telemetry = broadcaster_->get_telemetry();
        t.glass_to_margin_latency_ms = t.margin_telemetry.mean_emission_latency_ms;
    }
    if (engine_) {
        t.engine_telemetry = engine_->get_telemetry();
    }
    t.is_pipeline_active = is_active();
    return t;
}

} // namespace SurgicalCore::AI
