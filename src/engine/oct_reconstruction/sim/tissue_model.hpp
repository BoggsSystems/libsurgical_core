#pragma once

#include <cstdint>
#include <vector>
#include <string>
#include <stdexcept>
#include <algorithm>

namespace SurgicalCore::Simulation {

// Matches SmartMohs.Pathology.HistologyClass from protos/margin_coordinates.fbs
enum class HistologyClass : uint8_t {
    NORMAL_DERMIS = 0,
    BCC_NODULAR = 1,
    BCC_INFILTRATIVE_SCLEROSING = 2,
    BCC_SUPERFICIAL = 3,
    SCC_IN_SITU = 4,
    SCC_INVASIVE = 5,
    MELANOMA_IN_SITU = 6,
    BENIGN_INFLAMMATION = 7,
    ADNEXAL_HAIR_FOLLICLE = 8,
    ADNEXAL_SEBACEOUS_GLAND = 9,
    // Anatomical normal layers
    STRATUM_CORNEUM = 10,
    VIABLE_EPIDERMIS = 11,
    DERMAL_EPIDERMAL_JUNCTION = 12,
    PAPILLARY_DERMIS = 13,
    RETICULAR_DERMIS = 14
};

struct VoxelSample {
    float refractive_index{1.38f};          // Typical biological tissue: 1.34 - 1.50
    float scattering_coeff_mm{25.0f};       // Scattering coefficient in mm^-1
    float anisotropy_g{0.90f};              // Henyey-Greenstein g factor (0.85 - 0.95)
    float backscatter_efficiency{0.05f};    // Fraction of light backscattered at 180 degrees
    HistologyClass classification{HistologyClass::NORMAL_DERMIS};
};

struct Vec3f {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};

// High-performance Structure-of-Arrays (SoA) tissue volume representation
class TissueVolume {
public:
    TissueVolume(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch_um = {1.2f, 1.2f, 1.2f})
        : width_(width), height_(height), depth_(depth), pitch_um_(pitch_um) {
        if (width == 0 || height == 0 || depth == 0) {
            throw std::invalid_argument("TissueVolume dimensions must be non-zero");
        }
        const size_t total_voxels = static_cast<size_t>(width_) * height_ * depth_;
        refractive_index_.assign(total_voxels, 1.38f);
        scattering_coeff_mm_.assign(total_voxels, 25.0f);
        anisotropy_g_.assign(total_voxels, 0.90f);
        backscatter_efficiency_.assign(total_voxels, 0.05f);
        classification_.assign(total_voxels, HistologyClass::NORMAL_DERMIS);
    }

    [[nodiscard]] uint32_t width() const noexcept { return width_; }
    [[nodiscard]] uint32_t height() const noexcept { return height_; }
    [[nodiscard]] uint32_t depth() const noexcept { return depth_; }
    [[nodiscard]] Vec3f pitch_um() const noexcept { return pitch_um_; }
    [[nodiscard]] size_t total_voxels() const noexcept {
        return static_cast<size_t>(width_) * height_ * depth_;
    }

    [[nodiscard]] bool in_bounds(int32_t x, int32_t y, int32_t z) const noexcept {
        return (x >= 0 && x < static_cast<int32_t>(width_) &&
                y >= 0 && y < static_cast<int32_t>(height_) &&
                z >= 0 && z < static_cast<int32_t>(depth_));
    }

    [[nodiscard]] size_t index(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        return (static_cast<size_t>(z) * height_ + y) * width_ + x;
    }

    void set_sample(uint32_t x, uint32_t y, uint32_t z, const VoxelSample& sample) noexcept {
        if (!in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) return;
        const size_t idx = index(x, y, z);
        refractive_index_[idx] = sample.refractive_index;
        scattering_coeff_mm_[idx] = sample.scattering_coeff_mm;
        anisotropy_g_[idx] = sample.anisotropy_g;
        backscatter_efficiency_[idx] = sample.backscatter_efficiency;
        classification_[idx] = sample.classification;
    }

    [[nodiscard]] VoxelSample get_sample(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        if (!in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) {
            return {};
        }
        const size_t idx = index(x, y, z);
        return {
            refractive_index_[idx],
            scattering_coeff_mm_[idx],
            anisotropy_g_[idx],
            backscatter_efficiency_[idx],
            classification_[idx]
        };
    }

    // Direct memory access for SIMD / CUDA
    [[nodiscard]] const float* refractive_indices() const noexcept { return refractive_index_.data(); }
    [[nodiscard]] float* refractive_indices() noexcept { return refractive_index_.data(); }
    [[nodiscard]] const float* backscatter_efficiencies() const noexcept { return backscatter_efficiency_.data(); }
    [[nodiscard]] const HistologyClass* classifications() const noexcept { return classification_.data(); }
    [[nodiscard]] HistologyClass* classifications() noexcept { return classification_.data(); }

    // Physical coordinate converters
    [[nodiscard]] Vec3f voxel_to_um(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        return {x * pitch_um_.x, y * pitch_um_.y, z * pitch_um_.z};
    }

    void um_to_voxel(float x_um, float y_um, float z_um, int32_t& vx, int32_t& vy, int32_t& vz) const noexcept {
        vx = static_cast<int32_t>(x_um / pitch_um_.x);
        vy = static_cast<int32_t>(y_um / pitch_um_.y);
        vz = static_cast<int32_t>(z_um / pitch_um_.z);
    }

private:
    uint32_t width_;
    uint32_t height_;
    uint32_t depth_;
    Vec3f pitch_um_;

    std::vector<float> refractive_index_;
    std::vector<float> scattering_coeff_mm_;
    std::vector<float> anisotropy_g_;
    std::vector<float> backscatter_efficiency_;
    std::vector<HistologyClass> classification_;
};

} // namespace SurgicalCore::Simulation
