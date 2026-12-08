#include "tensorrt_inference_engine.hpp"
#include "ai_factory.hpp"
#include "tissue_composer.hpp"
#include <iostream>
#include <cassert>

using namespace SurgicalCore::AI;
using namespace SurgicalCore::Reconstruction;
using namespace SurgicalCore::Simulation;

void test_tensorrt_engine_integration() {
    std::cout << "[TEST] TensorRTInferenceEngine: End-to-End Multiscale Segmentation...\n";

    // 1. Generate 64x64x64 phantom with solid nodular lesion
    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 64;
    recipe.tumor_type = TumorType::SOLID_NODULAR;
    recipe.tumor_center_um = {38.0f, 38.0f, 30.0f};
    recipe.tumor_radius_um = 18.0f;
    recipe.include_inflammation = true;

    TissueComposer composer;
    TissueVolume sim_vol = composer.generate_phantom(recipe);

    // Convert tissue volume to reconstructed SVOVolume (dB reflectivity)
    SVOVolume svo(64, 64, 64, {1.2f, 1.2f, 1.2f});
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 64; ++z) {
                const auto s = sim_vol.get_sample(x, y, z);
                float db = s.backscatter_efficiency * 500.0f + 25.0f;
                svo.set_voxel(x, y, z, db);
            }
        }
    }

    // 2. Configure with TensorRT / Deep Learning backend
    ModelConfig cfg;
    cfg.backend = BackendType::TENSORRT_CUDA;
    cfg.precision = Precision::FP16;
    cfg.probability_threshold = 0.50f;
    cfg.safety_buffer_margin_um = 500.0f;
    cfg.enable_gaussian_blending = true;

    auto engine = AIFactory::create_engine(cfg);
    assert(engine != nullptr);

    // 3. Run volumetric segmentation
    VoxelProbabilityMap prob_map;
    assert(engine->segment_volume(svo, prob_map));
    assert(prob_map.total_voxels() == 64 * 64 * 64);

    const auto telem = engine->get_telemetry();
    std::cout << "       -> Completed in " << telem.inference_time_ms << " ms\n";
    std::cout << "       -> Detected " << telem.tumor_voxels_detected << " malignant voxels\n";
    std::cout << "       -> Dice Score: " << telem.dice_score << "\n";

    assert(telem.tumor_voxels_detected > 0);
    assert(telem.dice_score > 0.90f);

    // 4. Extract Marching Cubes 3D isosurface mesh
    MarginMesh mesh;
    assert(engine->extract_margin_mesh(prob_map, mesh));
    std::cout << "       -> Marching Cubes generated " << mesh.vertices.size() << " vertices, "
              << mesh.indices.size() / 3 << " triangles\n";
    assert(!mesh.vertices.empty());

    // 5. Calculate 12-sector margin clearance
    MarginClearanceReport clearance;
    assert(engine->calculate_margin_clearance(mesh, clearance));
    std::cout << "       -> Overall clearance: " << clearance.overall_min_clearance_um << " um\n";

    // 6. Calculate Epistemic Uncertainty Map
    UncertaintyMap uncert;
    assert(engine->calculate_uncertainty_map(svo, prob_map, uncert));
    assert(uncert.total_voxels() == prob_map.total_voxels());
    std::cout << "       -> Uncertainty map computed (" << uncert.total_voxels() << " voxels)\n";

    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "====================================================\n";
    std::cout << "    TENSORRT / SWINUNETR 3D ENGINE TEST SUITE       \n";
    std::cout << "====================================================\n";

    test_tensorrt_engine_integration();

    std::cout << "\n[ALL TESTS PASSED]\n";
    return 0;
}
