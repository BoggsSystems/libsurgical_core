#pragma once

#include "segmentation_interface.hpp"
#include <memory>

namespace SurgicalCore::AI {

class AIFactory {
public:
    static std::unique_ptr<ISegmentationEngine> create_engine(
        const ModelConfig& config = {}
    );

    static std::unique_ptr<ISegmentationEngine> create_onnx_engine(
        const std::string& model_path = "models/swinunetr_margin_v1.onnx"
    );
};

} // namespace SurgicalCore::AI
