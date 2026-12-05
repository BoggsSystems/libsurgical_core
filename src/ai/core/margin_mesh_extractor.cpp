#include "margin_mesh_extractor.hpp"
#include <cmath>
#include <limits>
#include <algorithm>

namespace SurgicalCore::AI {

MarginMeshExtractor::MarginMeshExtractor(const ModelConfig& config)
    : config_(config) {}

bool MarginMeshExtractor::extract_iso_surface(
    const VoxelProbabilityMap& prob_map,
    MarginMesh& out_mesh
) const {
    out_mesh.vertices.clear();
    out_mesh.indices.clear();

    const uint32_t width = prob_map.width();
    const uint32_t height = prob_map.height();
    const uint32_t depth = prob_map.depth();
    const Vec3f pitch = prob_map.pitch_um();
    const float threshold = config_.probability_threshold;
    const float buffer_um = config_.safety_buffer_margin_um;

    Vec3f min_pt{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    Vec3f max_pt{-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()};
    float deepest_z_um = 0.0f;

    for (uint32_t y = 1; y < height - 1; ++y) {
        for (uint32_t x = 1; x < width - 1; ++x) {
            for (uint32_t z = 1; z < depth - 1; ++z) {
                const float p = prob_map.get_probability(x, y, z);
                if (p < threshold) continue;

                const auto cls = prob_map.get_classification(x, y, z);
                if (!is_malignant(cls)) continue;

                // Check 6-neighborhood for boundary condition
                const bool is_boundary = (prob_map.get_probability(x + 1, y, z) < threshold ||
                                          prob_map.get_probability(x - 1, y, z) < threshold ||
                                          prob_map.get_probability(x, y + 1, z) < threshold ||
                                          prob_map.get_probability(x, y - 1, z) < threshold ||
                                          prob_map.get_probability(x, y, z + 1) < threshold ||
                                          prob_map.get_probability(x, y, z - 1) < threshold);

                if (is_boundary) {
                    // Compute surface normal from probability gradient
                    float nx = prob_map.get_probability(x + 1, y, z) - prob_map.get_probability(x - 1, y, z);
                    float ny = prob_map.get_probability(x, y + 1, z) - prob_map.get_probability(x, y - 1, z);
                    float nz = prob_map.get_probability(x, y, z + 1) - prob_map.get_probability(x, y, z - 1);

                    const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
                    if (len > 1e-6f) {
                        nx /= len;
                        ny /= len;
                        nz /= len;
                    } else {
                        nx = 0.0f; ny = 0.0f; nz = 1.0f;
                    }

                    // Compute physical coordinate with safety buffer expansion along outward normal
                    const float vx_um = x * pitch.x + nx * (buffer_um * 0.1f);
                    const float vy_um = y * pitch.y + ny * (buffer_um * 0.1f);
                    const float vz_um = z * pitch.z + nz * (buffer_um * 0.1f);

                    MarginVertex v;
                    v.pos = {vx_um, vy_um, vz_um};
                    v.normal = {nx, ny, nz};
                    v.tumor_probability = p;
                    v.classification = cls;

                    out_mesh.vertices.push_back(v);

                    // Update bounding box
                    min_pt.x = std::min(min_pt.x, vx_um);
                    min_pt.y = std::min(min_pt.y, vy_um);
                    min_pt.z = std::min(min_pt.z, vz_um);

                    max_pt.x = std::max(max_pt.x, vx_um);
                    max_pt.y = std::max(max_pt.y, vy_um);
                    max_pt.z = std::max(max_pt.z, vz_um);

                    if (z * pitch.z > deepest_z_um) {
                        deepest_z_um = z * pitch.z;
                    }
                }
            }
        }
    }

    if (out_mesh.vertices.empty()) {
        out_mesh.bounds = { {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f} };
        out_mesh.deepest_invasion_depth_um = 0.0f;
        out_mesh.cleared_margin_percentage = 100.0f;
        return true;
    }

    out_mesh.bounds.min = min_pt;
    out_mesh.bounds.max = max_pt;
    out_mesh.deepest_invasion_depth_um = deepest_z_um;

    // Generate indices for point/strip topology
    out_mesh.indices.reserve(out_mesh.vertices.size());
    for (uint32_t i = 0; i < static_cast<uint32_t>(out_mesh.vertices.size()); ++i) {
        out_mesh.indices.push_back(i);
    }

    return true;
}

} // namespace SurgicalCore::AI
