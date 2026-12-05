#pragma once

#include "renderer_interface.hpp"
#include "svo_raymarcher.hpp"
#include "async_timeline_sync.hpp"

#include <chrono>

namespace SurgicalCore::Renderer {

// High-Performance Multi-Threaded CPU/Headless Reference Renderer
class CPURenderer : public IRenderer {
public:
    explicit CPURenderer(std::shared_ptr<IAsyncTimelineSynchronizer> synchronizer = nullptr);
    ~CPURenderer() override = default;

    void set_camera(const Camera3D& camera) override;
    void set_slice_plane(const SlicePlane& plane) override;
    void set_config(const RenderConfig& config) override;

    void bind_volume(const SurgicalCore::Reconstruction::SVOVolume& volume) override;
    void bind_margin_mesh(const SurgicalCore::AI::MarginMesh& mesh) override;

    bool render_frame(Framebuffer& target) override;

    [[nodiscard]] RenderTelemetry get_telemetry() const noexcept override;
    [[nodiscard]] std::shared_ptr<IAsyncTimelineSynchronizer> get_synchronizer() const noexcept override;

private:
    void render_margin_overlay(Framebuffer& target, float half_w, float half_h,
                               const Vec3f& forward, const Vec3f& right, const Vec3f& up);

    Camera3D camera_;
    SlicePlane slice_plane_;
    RenderConfig config_;

    const SurgicalCore::Reconstruction::SVOVolume* volume_{nullptr};
    SurgicalCore::AI::MarginMesh margin_mesh_;

    std::shared_ptr<IAsyncTimelineSynchronizer> synchronizer_;
    SVORaymarcher raymarcher_;
    RenderTelemetry telemetry_;

    std::chrono::high_resolution_clock::time_point last_frame_time_;
};

} // namespace SurgicalCore::Renderer
