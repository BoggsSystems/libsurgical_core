#pragma once

#include <vector>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <stdexcept>
#include <algorithm>
#include <string>
#include <unordered_map>

namespace SurgicalCore::Reconstruction {

struct Vec3f {
    float x{1.2f};
    float y{1.2f};
    float z{1.2f};
};

// 3D Volumetric cellular histology volume supporting multi-planar reconstruction (MPR)
class SVOVolume {
public:
    SVOVolume(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch = {1.2f, 1.2f, 1.2f})
        : width_(width), height_(height), depth_(depth), pitch_um_(pitch) {
        if (width == 0 || height == 0 || depth == 0) {
            throw std::invalid_argument("SVOVolume dimensions must be non-zero");
        }
        voxels_.assign(static_cast<size_t>(width_) * height_ * depth_, 0.0f);
    }

    [[nodiscard]] uint32_t width() const noexcept { return width_; }
    [[nodiscard]] uint32_t height() const noexcept { return height_; }
    [[nodiscard]] uint32_t depth() const noexcept { return depth_; }
    [[nodiscard]] Vec3f pitch_um() const noexcept { return pitch_um_; }
    [[nodiscard]] size_t total_voxels() const noexcept { return voxels_.size(); }
    [[nodiscard]] const float* data() const noexcept { return voxels_.data(); }
    [[nodiscard]] float* data() noexcept { return voxels_.data(); }

    [[nodiscard]] bool in_bounds(int32_t x, int32_t y, int32_t z) const noexcept {
        return (x >= 0 && x < static_cast<int32_t>(width_) &&
                y >= 0 && y < static_cast<int32_t>(height_) &&
                z >= 0 && z < static_cast<int32_t>(depth_));
    }

    [[nodiscard]] size_t index(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        return (static_cast<size_t>(y) * depth_ + z) * width_ + x;
    }

    void set_voxel(uint32_t x, uint32_t y, uint32_t z, float val) noexcept {
        if (in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) {
            voxels_[index(x, y, z)] = val;
            ++generation_;
        }
    }

    [[nodiscard]] uint64_t generation() const noexcept { return generation_; }
    void bump_generation() noexcept { ++generation_; }

    [[nodiscard]] float get_voxel(uint32_t x, uint32_t y, uint32_t z) const noexcept {
        if (!in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) {
            return 0.0f;
        }
        return voxels_[index(x, y, z)];
    }

    // Insert an entire reconstructed 2D B-scan slice at Y-index (contiguous DMA layout)
    void insert_b_scan(uint32_t y, const float* slice_data, size_t count) noexcept {
        if (y >= height_ || !slice_data) return;
        const size_t expected = static_cast<size_t>(width_) * depth_;
        const size_t to_copy = std::min(count, expected);
        std::memcpy(voxels_.data() + (static_cast<size_t>(y) * expected), slice_data, to_copy * sizeof(float));
        ++generation_;
    }

    // Insert a contiguous 3D rolling slab starting at start_y with zero per-voxel index arithmetic
    void insert_slab(uint32_t start_y, uint32_t num_slices, const float* slab_data, size_t count) noexcept {
        if (start_y >= height_ || num_slices == 0 || !slab_data) return;
        const uint32_t clamped_slices = std::min(num_slices, height_ - start_y);
        const size_t slice_stride = static_cast<size_t>(width_) * depth_;
        const size_t max_floats = static_cast<size_t>(clamped_slices) * slice_stride;
        const size_t to_copy = std::min(count, max_floats);
        std::memcpy(voxels_.data() + (static_cast<size_t>(start_y) * slice_stride), slab_data, to_copy * sizeof(float));
        ++generation_;
    }

    // Extract horizontal en-face optical slice at depth Z
    void extract_en_face_slice(uint32_t z, std::vector<float>& out_slice) const {
        if (z >= depth_) return;
        out_slice.resize(static_cast<size_t>(width_) * height_);
        for (uint32_t y = 0; y < height_; ++y) {
            for (uint32_t x = 0; x < width_; ++x) {
                out_slice[static_cast<size_t>(y) * width_ + x] = get_voxel(x, y, z);
            }
        }
    }

    // Optional named auxiliary channels (e.g., PS-OCT birefringence retardance, speckle-variance flow)
    void ensure_channel(const std::string& name, float default_value = 0.0f) {
        auto [it, inserted] = aux_channels_.try_emplace(name);
        if (inserted) {
            it->second.assign(voxels_.size(), default_value);
        }
    }

    [[nodiscard]] bool has_channel(const std::string& name) const noexcept {
        return aux_channels_.find(name) != aux_channels_.end();
    }

    void set_channel_voxel(const std::string& name, uint32_t x, uint32_t y, uint32_t z, float val) noexcept {
        auto it = aux_channels_.find(name);
        if (it == aux_channels_.end()) return;
        if (in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) {
            it->second[index(x, y, z)] = val;
        }
    }

    [[nodiscard]] float get_channel_voxel(const std::string& name, uint32_t x, uint32_t y, uint32_t z) const noexcept {
        auto it = aux_channels_.find(name);
        if (it == aux_channels_.end()) return 0.0f;
        if (!in_bounds(static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z))) {
            return 0.0f;
        }
        return it->second[index(x, y, z)];
    }

    [[nodiscard]] const std::vector<float>* channel_data(const std::string& name) const noexcept {
        auto it = aux_channels_.find(name);
        return (it != aux_channels_.end()) ? &it->second : nullptr;
    }

    [[nodiscard]] std::vector<float>* channel_data(const std::string& name) noexcept {
        auto it = aux_channels_.find(name);
        return (it != aux_channels_.end()) ? &it->second : nullptr;
    }

private:
    uint32_t width_;
    uint32_t height_;
    uint32_t depth_;
    Vec3f pitch_um_;
    uint64_t generation_{1};
    std::vector<float> voxels_;
    std::unordered_map<std::string, std::vector<float>> aux_channels_;
};

} // namespace SurgicalCore::Reconstruction
