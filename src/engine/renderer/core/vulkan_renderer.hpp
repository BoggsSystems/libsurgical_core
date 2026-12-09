#pragma once

#include "renderer_interface.hpp"
#include "vulkan_types.hpp"
#include "svo_raymarcher.hpp"
#include "async_timeline_sync.hpp"
#include "marching_cubes.hpp"
#include "segmentation_types.hpp"

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
#include "metal/metal_gpu_raymarcher.hpp"
#endif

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
    ~VulkanRenderer() override;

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
    [[nodiscard]] bool is_hardware_gpu() const noexcept { return device_info_.is_hardware_gpu; }
    [[nodiscard]] bool is_vulkan_compute_ready() const noexcept;
    [[nodiscard]] uint64_t vulkan_dispatch_count() const noexcept;
    [[nodiscard]] uint64_t vulkan_marching_cubes_dispatch_count() const noexcept;
    [[nodiscard]] Vulkan::VulkanWorkgroupDispatch calculate_dispatch_dimensions() const noexcept;
    void set_backend_mode(Vulkan::ComputeBackendMode mode) noexcept;

    // Hardware GPU Translucent Glowing 3D d_SDF Safety-Margin Shells & Modality Palette
    bool bind_sdf_volume(
        const float* sdf_um_xyz,
        uint32_t width,
        uint32_t height,
        uint32_t depth,
        uint64_t generation_id = 1);
    void clear_sdf_volume() noexcept;
    void set_sdf_shell_params(
        float safety_floor_um,
        float min_sdf_um,
        bool armed = false,
        float time_phase = 0.0f) noexcept;
    void set_sdf_warn_band_um(float warn_band_um) noexcept;
    void set_modality_palette(uint32_t palette_index) noexcept;
    void clear_modality_palette() noexcept;

    [[nodiscard]] float safety_floor_um() const noexcept { return safety_floor_um_; }
    [[nodiscard]] float min_sdf_um() const noexcept { return min_sdf_um_; }
    [[nodiscard]] float sdf_warn_band_um() const noexcept { return warn_band_um_; }
    [[nodiscard]] uint32_t modality_palette() const noexcept { return modality_palette_; }
    [[nodiscard]] bool has_sdf_volume() const noexcept { return has_sdf_volume_; }

    // Marching Cubes Live Iso-Surface Generation & Binding
    bool extract_and_bind_marching_cubes_surface(float iso_threshold = 25.0f, float tumor_threshold = 50.0f);
    [[nodiscard]] const SurgicalCore::AI::MarginMesh& get_extracted_surface_mesh() const noexcept;

private:
    struct VulkanContext;

    void initialize_device();
    bool initialize_vulkan_backend();
    void shutdown_vulkan_backend() noexcept;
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
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    std::unique_ptr<Metal::MetalGpuRaymarcher> metal_raymarcher_;
#endif
    std::unique_ptr<VulkanContext> vk_;

    bool     has_sdf_volume_{false};
    float    safety_floor_um_{500.0f};
    float    min_sdf_um_{1000.0f};
    float    warn_band_um_{300.0f};
    bool     armed_state_{false};
    float    time_phase_{0.0f};
    uint32_t modality_palette_{0};
    bool     use_modality_palette_{false};

    Vulkan::VulkanDeviceInfo device_info_;
    RenderTelemetry telemetry_;
    std::chrono::high_resolution_clock::time_point last_frame_time_;
};

} // namespace SurgicalCore::Renderer
