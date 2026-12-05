#include "ai_factory.hpp"
#include "cpu_inference_engine.hpp"
#include "tensorrt_inference_engine.hpp"
#include "onnx_inference_engine.hpp"

namespace SurgicalCore::AI {

std::unique_ptr<ISegmentationEngine> AIFactory::create_engine(
    const ModelConfig& config
) {
    if (config.backend == BackendType::ONNX_RUNTIME) {
        return std::make_unique<ONNXInferenceEngine>(config);
    }
    if (config.backend == BackendType::TENSORRT_CUDA) {
        return std::make_unique<TensorRTInferenceEngine>(config);
    }
    return std::make_unique<CPUInferenceEngine>(config);
}

std::unique_ptr<ISegmentationEngine> AIFactory::create_onnx_engine(
    const std::string& model_path
) {
    ModelConfig cfg;
    cfg.backend = BackendType::ONNX_RUNTIME;
    cfg.model_file_path = model_path;
    return std::make_unique<ONNXInferenceEngine>(cfg);
}

} // namespace SurgicalCore::AI
