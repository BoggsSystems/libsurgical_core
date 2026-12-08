#pragma once

#include "renderer_interface.hpp"
#include "vulkan_types.hpp"
#include "svo_raymarcher.hpp"
#include "async_timeline_sync.hpp"
#include "marching_cubes.hpp"
#include "segmentation_types.hpp"

#include <memory>
#include <vector>
#include <chrono>

namespace SurgicalCore::Renderer {

// Vulkan 1.3 Viewport Renderer
// Encapsulates compute pipeline state, push constant dispatch,
// Marching Cubes live iso-surface generation, and multi-queue synchronization
class VulkanRenderer : public IRenderer {
public:
    VulkanRenderer();
    explicit VulkanRenderer(std::shared_ptr<IAsyncTimelineSynchronizer> synchronizer);
    ~VulkanRenderer() override = default;

    void set_camera(const Camera3D& camera) override;
    void set_slice_plane(const SlicePlane& plane) override;
    void set_config(const RenderConfig& config) override;

    void bind_volume(const SurgicalCore::Reconstruction::SVOVolume& volume) override;
    void bind_margin_mesh(const SurgicalCore::AI::MarginMesh& mesh) override;

    bool render_frame(Framebuffer& target) override;

    [[nodiscard]] RenderTelemetry get_telemetry() const noexcept override;
    [[nodiscard]] std::shared_ptr<IAsyncTimelineSynchronizer> get_synchronizer() const noexcept override;

    // Vulkan 1.3 push constant encoder (std430, 128 bytes)
    [[nodiscard]] Vulkan::PushConstantBlock encode_push_constants() const noexcept;

    // Vulkan 1.3 Marching Cubes push constant encoder (32 bytes)
    [[nodiscard]] Vulkan::MCPushConstants encode_marching_cubes_push_constants(float iso_threshold) const noexcept;

    // Vulkan Device & Compute Dispatch Information
    [[nodiscard]] Vulkan::VulkanDeviceInfo get_device_info() const noexcept;
    [[nodiscard]] bool is_native_vulkan_linked() const noexcept { return device_info_.is_native_vulkan_linked; }
    [[nodiscard]] Vulkan::VulkanWorkgroupDispatch calculate_dispatch_dimensions() const noexcept;
    void set_backend_mode(Vulkan::ComputeBackendMode mode) noexcept;

    // Marching Cubes Live Iso-Surface Generation & Binding
    bool extract_and_bind_marching_cubes_surface(float iso_threshold = 25.0f, float tumor_threshold = 50.0f);
    [[nodiscard]] const SurgicalCore::AI::MarginMesh& get_extracted_surface_mesh() const noexcept;

private:
    void initialize_device();
    void render_margin_overlay(Framebuffer& target, float half_w, float half_h,
                               const Vec3f& forward, const Vec3f& right, const Vec3f& up);

    Camera3D camera_;
    SlicePlane slice_plane_;
    RenderConfig config_;

    const SurgicalCore::Reconstruction::SVOVolume* volume_{nullptr};
    SurgicalCore::AI::MarginMesh margin_mesh_;
    SurgicalCore::AI::MarginMesh extracted_surface_mesh_;
    std::shared_ptr<IAsyncTimelineSynchronizer> synchronizer_;
    std::unique_ptr<SurgicalCore::AI::MarchingCubesExtractor> marching_cubes_extractor_;
    SVORaymarcher raymarcher_;
    Vulkan::VulkanDeviceInfo device_info_;
    RenderTelemetry telemetry_;
    std::chrono::high_resolution_clock::time_point last_frame_time_;
};

} // namespace SurgicalCore::Renderer
