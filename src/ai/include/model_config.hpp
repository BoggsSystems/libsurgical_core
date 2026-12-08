#pragma once

#include <cstdint>
#include <string>

namespace SurgicalCore::AI {

enum class BackendType : uint8_t {
    CPU_HEURISTIC = 0,
    TENSORRT_CUDA = 1,
    ONNX_RUNTIME = 2
};

enum class Precision : uint8_t {
    FP32 = 0,
    FP16 = 1,
    INT8 = 2
};

struct ModelConfig {
    std::string model_name{"SwinUNETR_3D_SurgicalMargin_v1"};
    BackendType backend{BackendType::CPU_HEURISTIC};
    Precision precision{Precision::FP16};
    std::string model_file_path{"models/micro_unet3d_64.onnx"};
    std::string engine_cache_path{"models/micro_unet3d_64.engine"};
    bool allow_heuristic_fallback{false}; // Must remain false in clinical/production operation

    float probability_threshold{0.50f};      // Minimum confidence to classify as tumor
    float safety_buffer_margin_um{500.0f};   // 0.5 mm conservative surgical margin
    uint32_t min_tumor_cluster_voxels{8};    // Minimum contiguous positive voxels to filter single-pixel noise

    // Morphological & Mimic Discrimination Toggles
    bool enable_boundary_morphology{true};
    bool enable_stromal_cleft_detection{true};
    bool enable_structural_continuity_tracing{true};
    bool enable_inflammation_filtering{true};
    float surface_layer_thickness_mean_um{75.0f};
    float min_target_depth_um{20.0f};
    float max_target_depth_um{4500.0f};

    // Sliding Window Inference Grid & Gaussian Blending
    uint32_t window_size_x{64};
    uint32_t window_size_y{64};
    uint32_t window_size_z{64};
    uint32_t stride_x{32};
    uint32_t stride_y{32};
    uint32_t stride_z{32};
    bool enable_gaussian_blending{true};
    float gaussian_sigma{0.25f}; // Relative to patch window size

    // Uncertainty Estimation & Margins
    bool enable_uncertainty_map{true};
    float uncertainty_threshold{0.45f}; // Entropy threshold for amber alerts
    uint32_t num_mc_samples{4};         // Monte Carlo perturbation passes
};

} // namespace SurgicalCore::AI
