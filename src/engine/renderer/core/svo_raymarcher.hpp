#pragma once

#include "renderer_interface.hpp"
#include "pseudocolor_shader.hpp"

namespace SurgicalCore::Renderer {

// Core Sparse Voxel Octree (SVO) Raymarcher
class SVORaymarcher : public ISVORaymarcher {
public:
    explicit SVORaymarcher(PseudocolorShader shader = PseudocolorShader{});
    ~SVORaymarcher() override = default;

    ColorRGBA32F march_ray(
        const Vec3f& ray_origin,
        const Vec3f& ray_dir,
        const SlicePlane& slice,
        const SurgicalCore::Reconstruction::SVOVolume& volume,
        float& hit_depth) override;

    void set_step_size(float step_size_um) noexcept { step_size_um_ = step_size_um; }
    void set_color_mode(PseudocolorMode mode) noexcept { color_mode_ = mode; }
    void set_early_termination_alpha(float alpha) noexcept { early_alpha_ = alpha; }

    [[nodiscard]] float step_size() const noexcept { return step_size_um_; }
    [[nodiscard]] PseudocolorMode color_mode() const noexcept { return color_mode_; }

private:
    PseudocolorShader shader_;
    float step_size_um_{1.2f};
    PseudocolorMode color_mode_{PseudocolorMode::DIGITAL_HE};
    float early_alpha_{0.98f};
};

} // namespace SurgicalCore::Renderer
