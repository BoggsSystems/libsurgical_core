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
        const std::string& model_path = "models/micro_unet3d_64.onnx",
        bool allow_heuristic_fallback = false
    );
};

} // namespace SurgicalCore::AI
