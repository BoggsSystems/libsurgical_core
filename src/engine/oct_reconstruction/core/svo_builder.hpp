#pragma once

#include "svo_volume.hpp"
#include "reconstruction_interface.hpp"
#include <memory>

namespace SurgicalCore::Reconstruction {

class SVOBuilder {
public:
    SVOBuilder() = default;
    SVOBuilder(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch = {1.2f, 1.2f, 1.2f});

    void init_volume(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch = {1.2f, 1.2f, 1.2f});

    bool insert_slice(uint32_t y_index, const ReconstructedBScanView& slice);

    [[nodiscard]] const SVOVolume& get_volume() const { return *volume_; }
    [[nodiscard]] std::shared_ptr<SVOVolume> get_shared_volume() const { return volume_; }

    [[nodiscard]] bool is_complete() const noexcept {
        return slices_inserted_ >= height_;
    }

private:
    uint32_t width_{0};
    uint32_t height_{0};
    uint32_t depth_{0};
    uint32_t slices_inserted_{0};
    std::shared_ptr<SVOVolume> volume_;
};

} // namespace SurgicalCore::Reconstruction
