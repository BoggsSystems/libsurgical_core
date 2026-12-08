#include "segmentation_types.hpp"
#include "model_config.hpp"
#include "segmentation_interface.hpp"
#include "ai_factory.hpp"
#include "svo_volume.hpp"

// From Phase 2
#include "tissue_composer.hpp"

#include <iostream>
#include <cassert>
#include <cmath>

using namespace SurgicalCore::AI;
using namespace SurgicalCore::Reconstruction;
using namespace SurgicalCore::Simulation;

void test_cellular_discriminator_and_infiltrative_pathology() {
    std::cout << "[TEST] 3D Swin UNETR & Infiltrative Strand Detection...\n";

    // 1. Generate an infiltrative pathology phantom from Phase 2
    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 64;
    recipe.tumor_type = TumorType::INFILTRATIVE_STRANDS;
    recipe.tumor_center_um = {38.0f, 38.0f, 35.0f};
    recipe.tumor_radius_um = 20.0f;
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

    // 2. Configure AI engine
    ModelConfig cfg;
    cfg.probability_threshold = 0.50f;
    cfg.safety_buffer_margin_um = 500.0f;

    auto ai_engine = AIFactory::create_engine(cfg);
    VoxelProbabilityMap prob_map;

    // 3. Run 3D segmentation
    assert(ai_engine->segment_volume(svo, prob_map));
    assert(prob_map.total_voxels() == 64 * 64 * 64);

    auto telem = ai_engine->get_telemetry();
    std::cout << "       -> Segmented 262k voxels in " << telem.inference_time_ms << " ms\n"
              << "       -> Detected " << telem.tumor_voxels_detected << " tumor voxels\n"
              << "       -> Rejected " << telem.mimic_voxels_rejected << " mimic voxels\n";

    assert(telem.inference_time_ms < 150.0); // Real-time CPU target
    assert(telem.tumor_voxels_detected > 0);
    std::cout << "       -> PASS\n";
}

void test_inflammation_mimic_suppression() {
    std::cout << "[TEST] Inflammatory Lymphocyte Mimic Suppression (False Positive Filter)...\n";
    // Volume with pure inflammation
    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 48;
    recipe.tumor_type = TumorType::NONE;
    recipe.include_inflammation = true;

    TissueComposer composer;
    TissueVolume sim_vol = composer.generate_phantom(recipe);

    SVOVolume svo(64, 64, 48, {1.2f, 1.2f, 1.2f});
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 48; ++z) {
                const auto s = sim_vol.get_sample(x, y, z);
                float db = (s.classification == SurgicalCore::Simulation::HistologyClass::BENIGN_INFLAMMATION) ? 42.0f : 20.0f;
                svo.set_voxel(x, y, z, db);
            }
        }
    }

    auto ai_engine = AIFactory::create_engine();
    VoxelProbabilityMap prob_map;
    assert(ai_engine->segment_volume(svo, prob_map));

    auto telem = ai_engine->get_telemetry();
    // Confirms mimics are filtered out rather than triggering false-positive tumor alarms
    std::cout << "       -> Mimic Filter Count: " << telem.mimic_voxels_rejected
              << ", False Tumor Alarms: " << telem.tumor_voxels_detected << "\n";
    assert(telem.tumor_voxels_detected == 0);
    std::cout << "       -> PASS\n";
}

void test_margin_mesh_extraction() {
    std::cout << "[TEST] 3D Margin Iso-Surface Mesh Extractor (Sub-Millimeter Buffer)...\n";
    VoxelProbabilityMap prob_map(32, 32, 32, {1.2f, 1.2f, 1.2f});

    // Create a spherical tumor cluster in the center
    for (int y = 10; y <= 22; ++y) {
        for (int x = 10; x <= 22; ++x) {
            for (int z = 10; z <= 22; ++z) {
                float dist = std::sqrt((x - 16) * (x - 16) + (y - 16) * (y - 16) + (z - 16) * (z - 16));
                if (dist <= 5.0f) {
                    prob_map.set_voxel(x, y, z, 0.95f, SurgicalCore::AI::TissueClass::TARGET_PATHOLOGY);
                }
            }
        }
    }

    auto ai_engine = AIFactory::create_engine();
    MarginMesh mesh;
    assert(ai_engine->extract_margin_mesh(prob_map, mesh));

    assert(!mesh.vertices.empty());
    assert(!mesh.indices.empty());
    assert(mesh.deepest_invasion_depth_um > 0.0f);

    // Verify normals are normalized
    for (const auto& v : mesh.vertices) {
        float norm_len = std::sqrt(v.normal.x * v.normal.x + v.normal.y * v.normal.y + v.normal.z * v.normal.z);
        assert(std::abs(norm_len - 1.0f) < 1e-4f);
        assert(v.tumor_probability >= 0.50f);
    }
    std::cout << "       -> Extracted " << mesh.vertices.size() << " surface vertices with normals\n";
    std::cout << "       -> Deepest Invasion: " << mesh.deepest_invasion_depth_um << " um\n";
    std::cout << "       -> PASS\n";
}

void test_3d_depth_profiler_and_sectors() {
    std::cout << "[TEST] 3D Invasion Depth Profiler & 12-Sector Margin Clearance...\n";
    VoxelProbabilityMap prob_map(64, 64, 32, {1.2f, 1.2f, 1.2f});

    // Place a lesion touching the 12 o'clock (North) margin
    for (int y = 56; y < 64; ++y) { // Near northern edge
        for (int x = 28; x <= 36; ++x) {
            for (int z = 5; z <= 15; ++z) {
                prob_map.set_voxel(x, y, z, 0.90f, SurgicalCore::AI::TissueClass::TARGET_PATHOLOGY);
            }
        }
    }

    auto ai_engine = AIFactory::create_engine();
    DepthProfile profile;
    assert(ai_engine->calculate_depth_profile(prob_map, profile));

    assert(profile.max_invasion_depth_um > 0.0f);
    // Sector 0 (12 o'clock North) must be positive
    assert(profile.clock_sector_positive[0]);
    // Other sectors should be cleared
    assert(profile.cleared_margin_percentage < 100.0f);
    std::cout << "       -> Max Depth: " << profile.max_invasion_depth_um << " um\n";
    std::cout << "       -> Cleared Margin: " << profile.cleared_margin_percentage << "% (12 o'clock positive)\n";
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "========================================================\n"
              << " Running SurgicalCore Phase 5 AI Segmentation Unit Tests\n"
              << "========================================================\n";

    test_cellular_discriminator_and_infiltrative_pathology();
    test_inflammation_mimic_suppression();
    test_margin_mesh_extraction();
    test_3d_depth_profiler_and_sectors();

    std::cout << "========================================================\n"
              << " All Phase 5 AI Segmentation Tests PASSED Successfully!\n"
              << "========================================================\n";
    return 0;
}
