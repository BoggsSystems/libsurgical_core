#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>
#include <string>
#include <array>

namespace SurgicalCore::AI {

// Matches SurgicalCore.Pathology.TissueClass from protos/margin_coordinates.fbs
enum class TissueClass : uint8_t {
    BACKGROUND = 0,
    NORMAL_TISSUE = 1,
    TARGET_PATHOLOGY = 2,
    INFILTRATIVE_PATHOLOGY = 3,
    SUPERFICIAL_PATHOLOGY = 4,
    BENIGN_INFLAMMATION = 5,
    BOUNDARY_STRUCTURE = 6,
    ADNEXAL_OR_STROMAL_FEATURE = 7
};

[[nodiscard]] inline bool is_malignant(TissueClass cls) noexcept {
    return (cls == TissueClass::TARGET_PATHOLOGY ||
            cls == TissueClass::INFILTRATIVE_PATHOLOGY ||
            cls == TissueClass::SUPERFICIAL_PATHOLOGY);
}

struct Vec3f {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};

struct BoundingBox3D {
    Vec3f min{0.0f, 0.0f, 0.0f};
    Vec3f max{0.0f, 0.0f, 0.0f};
};

struct MarginVertex {
    Vec3f pos;
    Vec3f normal;
    float tumor_probability{0.0f}; // 0.00 to 1.00
    TissueClass classification{TissueClass::NORMAL_TISSUE};
};

// 3D Voxel-level probability map
class VoxelProbabilityMap {
public:
    VoxelProbabilityMap() = default;
    VoxelProbabilityMap(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch = {1.2f, 1.2f, 1.2f})
        : width_(width), height_(height), depth_(depth), pitch_um_(pitch) {
        const size_t total = static_cast<size_t>(width_) * height_ * depth_;
        probabilities_.assign(total, 0.0f);
        classifications_.assign(total, TissueClass::NORMAL_TISSUE);
    }

    [[nodiscard]] uint32_t width() const noexcept { return width_; }
    [[nodiscard]] uint32_t height() const noexcept { return height_; }
    [[nodiscard]] uint32_t depth() const noexcept { return depth_; }
    [[nodiscard]] Vec3f pitch_um() const noexcept { return pitch_um_; }
    [[nodiscard]] size_t total_voxels() const noexcept { return probabilities_.size(); }

    [[nodiscard]] size_t index(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        return (static_cast<size_t>(y) * depth_ + z) * width_ + x;
    }

    [[nodiscard]] bool in_bounds(int32_t x, int32_t y, int32_t z) const noexcept {
        return (x >= 0 && x < static_cast<int32_t>(width_) &&
                y >= 0 && y < static_cast<int32_t>(height_) &&
                z >= 0 && z < static_cast<int32_t>(depth_));
    }

    void set_voxel(uint32_t x, uint32_t y, uint32_t z, float prob, TissueClass cls) noexcept {
        if (in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) {
            const size_t idx = index(x, y, z);
            probabilities_[idx] = prob;
            classifications_[idx] = cls;
        }
    }

    [[nodiscard]] float get_probability(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        if (!in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) return 0.0f;
        return probabilities_[index(x, y, z)];
    }

    [[nodiscard]] TissueClass get_classification(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        if (!in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) {
            return TissueClass::NORMAL_TISSUE;
        }
        return classifications_[index(x, y, z)];
    }

    [[nodiscard]] const float* probabilities() const noexcept { return probabilities_.data(); }
    [[nodiscard]] float* probabilities() noexcept { return probabilities_.data(); }
    [[nodiscard]] const TissueClass* classifications() const noexcept { return classifications_.data(); }
    [[nodiscard]] TissueClass* classifications() noexcept { return classifications_.data(); }

    // Reuses underlying heap allocation across rolling 64^3 dirty-brick cycles (zero malloc jitter)
    void reset_dimensions(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch = {1.2f, 1.2f, 1.2f}) {
        width_ = width;
        height_ = height;
        depth_ = depth;
        pitch_um_ = pitch;
        const size_t total = static_cast<size_t>(width_) * height_ * depth_;
        probabilities_.resize(total);
        classifications_.resize(total);
    }

private:
    uint32_t width_{0};
    uint32_t height_{0};
    uint32_t depth_{0};
    Vec3f pitch_um_{1.2f, 1.2f, 1.2f};
    std::vector<float> probabilities_;
    std::vector<TissueClass> classifications_;
};

// 3D Polygon iso-surface matching protos/margin_coordinates.fbs MarginVolumeIsoSurface
struct MarginMesh {
    uint32_t stage_id{1};
    uint64_t timestamp_ns{0};
    Vec3f voxel_pitch_um{1.2f, 1.2f, 1.2f};
    BoundingBox3D bounds;
    std::vector<MarginVertex> vertices;
    std::vector<uint32_t> indices;
    float deepest_invasion_depth_um{0.0f};
    float cleared_margin_percentage{100.0f}; // 0.0 to 100.0%

    void clear() noexcept {
        vertices.clear();
        indices.clear();
        bounds = BoundingBox3D{};
        deepest_invasion_depth_um = 0.0f;
        cleared_margin_percentage = 100.0f;
    }
};

// 12-sector surgical clock margin audit
struct DepthProfile {
    float max_invasion_depth_um{0.0f};
    float surface_layer_thickness_mean_um{75.0f};
    Vec3f deepest_point_um{0.0f, 0.0f, 0.0f};
    float cleared_margin_percentage{100.0f};
    std::array<bool, 12> clock_sector_positive{false}; // True if tumor touches margin at that hour (1 to 12)
};

// Voxel-level Epistemic Uncertainty Map
class UncertaintyMap {
public:
    UncertaintyMap() = default;
    UncertaintyMap(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch = {1.2f, 1.2f, 1.2f})
        : width_(width), height_(height), depth_(depth), pitch_um_(pitch) {
        const size_t total = static_cast<size_t>(width_) * height_ * depth_;
        entropy_.assign(total, 0.0f);
        variance_.assign(total, 0.0f);
    }

    [[nodiscard]] uint32_t width() const noexcept { return width_; }
    [[nodiscard]] uint32_t height() const noexcept { return height_; }
    [[nodiscard]] uint32_t depth() const noexcept { return depth_; }
    [[nodiscard]] Vec3f pitch_um() const noexcept { return pitch_um_; }
    [[nodiscard]] size_t total_voxels() const noexcept { return entropy_.size(); }

    [[nodiscard]] size_t index(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        return (static_cast<size_t>(y) * depth_ + z) * width_ + x;
    }

    [[nodiscard]] bool in_bounds(int32_t x, int32_t y, int32_t z) const noexcept {
        return (x >= 0 && x < static_cast<int32_t>(width_) &&
                y >= 0 && y < static_cast<int32_t>(height_) &&
                z >= 0 && z < static_cast<int32_t>(depth_));
    }

    void set_uncertainty(uint32_t x, uint32_t y, uint32_t z, float ent, float var) noexcept {
        if (in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) {
            const size_t idx = index(x, y, z);
            entropy_[idx] = ent;
            variance_[idx] = var;
        }
    }

    void set_uncertainty_by_index(size_t idx, float ent, float var) noexcept {
        if (idx < entropy_.size()) {
            entropy_[idx] = ent;
            variance_[idx] = var;
        }
    }

    [[nodiscard]] float get_entropy(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        if (!in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) return 0.0f;
        return entropy_[index(x, y, z)];
    }

    [[nodiscard]] float get_variance(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        if (!in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) return 0.0f;
        return variance_[index(x, y, z)];
    }

    [[nodiscard]] const float* entropy_data() const noexcept { return entropy_.data(); }
    [[nodiscard]] const float* variance_data() const noexcept { return variance_.data(); }

private:
    uint32_t width_{0};
    uint32_t height_{0};
    uint32_t depth_{0};
    Vec3f pitch_um_{1.2f, 1.2f, 1.2f};
    std::vector<float> entropy_;
    std::vector<float> variance_;
};

// 3D Euclidean Margin Clearance & Clock-Sector Audit
struct MarginClearanceReport {
    float overall_min_clearance_um{0.0f};
    Vec3f closest_tumor_point_um{0.0f, 0.0f, 0.0f};
    Vec3f closest_margin_point_um{0.0f, 0.0f, 0.0f};
    bool is_margin_cleared{true};
    std::array<float, 12> sector_clearance_um{0.0f};
    std::array<bool, 12> sector_cleared{true};
    std::array<bool, 12> sector_amber_warning{false};
    uint32_t ambiguous_margin_voxels{0};
};

} // namespace SurgicalCore::AI
