#include "cpu_inference_engine.hpp"
#include <chrono>

namespace SurgicalCore::AI {

CPUInferenceEngine::CPUInferenceEngine() {
    ModelConfig default_cfg;
    configure(default_cfg);
}

CPUInferenceEngine::CPUInferenceEngine(const ModelConfig& config) {
    configure(config);
}

bool CPUInferenceEngine::configure(const ModelConfig& config) {
    config_ = config;
    discriminator_ = std::make_unique<CellularDiscriminator>(config_);
    mesh_extractor_ = std::make_unique<MarginMeshExtractor>(config_);
    depth_profiler_ = std::make_unique<DepthProfiler>(config_);
    configured_ = true;
    return true;
}

bool CPUInferenceEngine::segment_volume(
    const Reconstruction::SVOVolume& volume,
    VoxelProbabilityMap& out_map
) {
    if (!configured_) return false;

    const auto t_start = std::chrono::high_resolution_clock::now();

    const uint32_t width = volume.width();
    const uint32_t height = volume.height();
    const uint32_t depth = volume.depth();

    out_map = VoxelProbabilityMap(width, height, depth, {volume.pitch_um().x, volume.pitch_um().y, volume.pitch_um().z});

    uint64_t tumor_detected = 0;
    uint64_t mimics_rejected = 0;

    #pragma omp parallel for reduction(+:tumor_detected, mimics_rejected) schedule(dynamic)
    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            for (uint32_t z = 0; z < depth; ++z) {
                const auto [prob, cls] = discriminator_->classify_voxel(volume, x, y, z);
                out_map.set_voxel(x, y, z, prob, cls);

                if (is_malignant(cls) && prob >= config_.probability_threshold) {
                    tumor_detected++;
                } else if (cls == TissueClass::BENIGN_INFLAMMATION ||
                           cls == TissueClass::ADNEXAL_OR_STROMAL_FEATURE ||
                           cls == TissueClass::ADNEXAL_OR_STROMAL_FEATURE) {
                    mimics_rejected++;
                }
            }
        }
    }

    const auto t_end = std::chrono::high_resolution_clock::now();
    telemetry_.inference_time_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
    telemetry_.total_voxels_classified = volume.total_voxels();
    telemetry_.tumor_voxels_detected = tumor_detected;
    telemetry_.mimic_voxels_rejected = mimics_rejected;

    return true;
}

bool CPUInferenceEngine::extract_margin_mesh(
    const VoxelProbabilityMap& map,
    MarginMesh& out_mesh
) {
    if (!mesh_extractor_) return false;
    return mesh_extractor_->extract_iso_surface(map, out_mesh);
}

bool CPUInferenceEngine::calculate_depth_profile(
    const VoxelProbabilityMap& map,
    DepthProfile& out_profile
) {
    if (!depth_profiler_) return false;
    return depth_profiler_->compute_profile(map, out_profile);
}

} // namespace SurgicalCore::AI
