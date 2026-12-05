#include "marching_cubes.hpp"
#include <iostream>
#include <cassert>
#include <cmath>

using namespace SurgicalCore::AI;

void test_marching_cubes_sphere() {
    std::cout << "[TEST] MarchingCubes: Synthetic 3D Tumor Sphere Extraction...\n";

    // 40x40x40 volume, pitch 1.0 um
    const uint32_t N = 40;
    VoxelProbabilityMap prob_map(N, N, N, {1.0f, 1.0f, 1.0f});

    const float center_x = 20.0f;
    const float center_y = 20.0f;
    const float center_z = 20.0f;
    const float radius = 10.0f;

    for (uint32_t z = 0; z < N; ++z) {
        for (uint32_t y = 0; y < N; ++y) {
            for (uint32_t x = 0; x < N; ++x) {
                float dx = static_cast<float>(x) - center_x;
                float dy = static_cast<float>(y) - center_y;
                float dz = static_cast<float>(z) - center_z;
                float dist = std::sqrt(dx * dx + dy * dy + dz * dz);

                // Smooth sigmoidal falloff around radius = 10.0
                float prob = 1.0f / (1.0f + std::exp((dist - radius) * 1.5f));
                TissueClass cls = (prob >= 0.5f) ? TissueClass::TARGET_PATHOLOGY : TissueClass::NORMAL_TISSUE;
                prob_map.set_voxel(x, y, z, prob, cls);
            }
        }
    }

    MarchingCubesExtractor mc(0.50f);
    MarginMesh mesh;
    assert(mc.extract_mesh(prob_map, mesh));

    std::cout << "       -> Extracted " << mesh.vertices.size() << " vertices, "
              << mesh.indices.size() / 3 << " triangles\n";

    assert(!mesh.vertices.empty());
    assert(mesh.indices.size() == mesh.vertices.size()); // 1 index per vertex emitted
    assert(mesh.indices.size() % 3 == 0);

    // Verify bounds approximately center +/- radius
    std::cout << "       -> Bounds: X[" << mesh.bounds.min.x << ", " << mesh.bounds.max.x << "], "
              << "Y[" << mesh.bounds.min.y << ", " << mesh.bounds.max.y << "], "
              << "Z[" << mesh.bounds.min.z << ", " << mesh.bounds.max.z << "]\n";

    assert(std::abs(mesh.bounds.min.x - (center_x - radius)) < 1.5f);
    assert(std::abs(mesh.bounds.max.x - (center_x + radius)) < 1.5f);
    assert(std::abs(mesh.deepest_invasion_depth_um - (center_z + radius)) < 1.5f);

    // Verify vertex normals point outward from center
    int outward_count = 0;
    for (const auto& v : mesh.vertices) {
        float vx = v.pos.x - center_x;
        float vy = v.pos.y - center_y;
        float vz = v.pos.z - center_z;
        float dot = vx * v.normal.x + vy * v.normal.y + vz * v.normal.z;
        if (dot > 0.0f) {
            outward_count++;
        }
    }
    const float outward_ratio = static_cast<float>(outward_count) / static_cast<float>(mesh.vertices.size());
    std::cout << "       -> Outward-pointing normal ratio: " << outward_ratio * 100.0f << "%\n";
    assert(outward_ratio > 0.98f);

    std::cout << "       -> PASS\n";
}

void test_marching_cubes_empty_volume() {
    std::cout << "[TEST] MarchingCubes: Empty Volume (Clear Margins)...\n";

    VoxelProbabilityMap prob_map(30, 30, 30, {1.0f, 1.0f, 1.0f});
    // All voxels prob = 0.05
    for (uint32_t z = 0; z < 30; ++z) {
        for (uint32_t y = 0; y < 30; ++y) {
            for (uint32_t x = 0; x < 30; ++x) {
                prob_map.set_voxel(x, y, z, 0.05f, TissueClass::NORMAL_TISSUE);
            }
        }
    }

    MarchingCubesExtractor mc(0.50f);
    MarginMesh mesh;
    assert(mc.extract_mesh(prob_map, mesh));
    assert(mesh.vertices.empty());
    assert(mesh.indices.empty());
    assert(mesh.deepest_invasion_depth_um == 0.0f);

    std::cout << "       -> Zero triangles generated for clean volume\n";
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "====================================================\n";
    std::cout << "       MARCHING CUBES 3D MESH TEST SUITE            \n";
    std::cout << "====================================================\n";

    test_marching_cubes_sphere();
    test_marching_cubes_empty_volume();

    std::cout << "\n[ALL TESTS PASSED]\n";
    return 0;
}
