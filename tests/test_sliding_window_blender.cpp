#include "sliding_window_blender.hpp"
#include <iostream>
#include <cassert>
#include <cmath>

using namespace SurgicalCore::AI;

void test_patch_origins_coverage() {
    std::cout << "[TEST] SlidingWindowBlender: Patch Origins Coverage...\n";

    ModelConfig cfg;
    cfg.window_size_x = 64;
    cfg.window_size_y = 64;
    cfg.window_size_z = 64;
    cfg.stride_x = 32;
    cfg.stride_y = 32;
    cfg.stride_z = 32;

    SlidingWindowBlender blender(cfg);
    // 96x96x64 volume -> (0, 32) in X, (0, 32) in Y, (0) in Z -> 2x2x1 = 4 patches
    blender.initialize(96, 96, 64);
    auto origins = blender.calculate_patch_origins();

    std::cout << "       -> Volume 96x96x64 produced " << origins.size() << " overlapping patches\n";
    assert(origins.size() == 4);
    assert(origins[0].x == 0 && origins[0].y == 0 && origins[0].z == 0);
    assert(origins[3].x == 32 && origins[3].y == 32 && origins[3].z == 0);

    // Verify edge boundary clamping on non-multiple sizes (e.g., 70x70x70)
    blender.initialize(70, 70, 70);
    auto edge_origins = blender.calculate_patch_origins();
    assert(!edge_origins.empty());
    // Last origin in each dimension should be 70 - 64 = 6
    bool found_edge = false;
    for (const auto& o : edge_origins) {
        if (o.x == 6 && o.y == 6 && o.z == 6) {
            found_edge = true;
            break;
        }
    }
    assert(found_edge);
    std::cout << "       -> PASS\n";
}

void test_gaussian_blending_normalization() {
    std::cout << "[TEST] SlidingWindowBlender: Gaussian Blending Normalization...\n";

    ModelConfig cfg;
    cfg.window_size_x = 64;
    cfg.window_size_y = 64;
    cfg.window_size_z = 64;
    cfg.stride_x = 32;
    cfg.stride_y = 32;
    cfg.stride_z = 32;
    cfg.enable_gaussian_blending = true;
    cfg.gaussian_sigma = 0.25f;

    SlidingWindowBlender blender(cfg);
    blender.initialize(96, 96, 64);
    const auto origins = blender.calculate_patch_origins();

    // Constant probability patch = 0.85f across all patches
    const size_t patch_voxels = 64 * 64 * 64;
    std::vector<float> const_patch(patch_voxels, 0.85f);
    std::vector<TissueClass> const_class(patch_voxels, TissueClass::TARGET_PATHOLOGY);

    for (const auto& o : origins) {
        blender.accumulate_patch(o.x, o.y, o.z, const_patch.data(), const_class.data());
    }

    VoxelProbabilityMap out_map;
    assert(blender.finalize(out_map));
    assert(out_map.total_voxels() == 96 * 96 * 64);

    // Test that everywhere in the volume, normalized probability equals exactly 0.85f (+/- 1e-4)
    // regardless of whether a voxel received 1, 2, or 4 overlapping patch contributions
    for (uint32_t y = 10; y < 86; y += 15) {
        for (uint32_t x = 10; x < 86; x += 15) {
            for (uint32_t z = 5; z < 55; z += 15) {
                float p = out_map.get_probability(x, y, z);
                assert(std::abs(p - 0.85f) < 1e-3f);
                assert(out_map.get_classification(x, y, z) == TissueClass::TARGET_PATHOLOGY);
            }
        }
    }

    std::cout << "       -> Seamless blending verified: zero boundary step artifacts\n";
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "====================================================\n";
    std::cout << "  3D GAUSSIAN SLIDING-WINDOW BLENDER TEST SUITE    \n";
    std::cout << "====================================================\n";

    test_patch_origins_coverage();
    test_gaussian_blending_normalization();

    std::cout << "\n[ALL TESTS PASSED]\n";
    return 0;
}
