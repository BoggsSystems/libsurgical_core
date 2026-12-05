#pragma once

#include "renderer_types.hpp"
#include "svo_volume.hpp"
#include "segmentation_types.hpp"

#include <memory>

namespace SurgicalCore::Renderer {

// Abstract interface for asynchronous timeline synchronization (modeling Vulkan Timeline Semaphores)
class IAsyncTimelineSynchronizer {
public:
    virtual ~IAsyncTimelineSynchronizer() = default;

    // Atomically signal the semaphore to monotonically advance to new_value
    virtual void signal(uint64_t new_value) = 0;

    // Wait for the semaphore to reach or exceed wait_value within timeout_ns
    virtual bool wait(uint64_t wait_value, uint64_t timeout_ns) = 0;

    // Query current counter value
    [[nodiscard]] virtual uint64_t get_current_value() const noexcept = 0;
};

// Abstract interface for Sparse Voxel Raymarcher Core
class ISVORaymarcher {
public:
    virtual ~ISVORaymarcher() = default;

    // Cast a single ray through the volume, applying slicing and shading
    virtual ColorRGBA32F march_ray(
        const Vec3f& ray_origin,
        const Vec3f& ray_dir,
        const SlicePlane& slice,
        const SurgicalCore::Reconstruction::SVOVolume& volume,
        float& hit_depth) = 0;
};

// Abstract interface for Cockpit 3D Viewport Renderer
class IRenderer {
public:
    virtual ~IRenderer() = default;

    virtual void set_camera(const Camera3D& camera) = 0;
    virtual void set_slice_plane(const SlicePlane& plane) = 0;
    virtual void set_config(const RenderConfig& config) = 0;

    virtual void bind_volume(const SurgicalCore::Reconstruction::SVOVolume& volume) = 0;
    virtual void bind_margin_mesh(const SurgicalCore::AI::MarginMesh& mesh) = 0;

    // Render one 4K or target frame into Framebuffer
    virtual bool render_frame(Framebuffer& target) = 0;

    [[nodiscard]] virtual RenderTelemetry get_telemetry() const noexcept = 0;
    [[nodiscard]] virtual std::shared_ptr<IAsyncTimelineSynchronizer> get_synchronizer() const noexcept = 0;
};

} // namespace SurgicalCore::Renderer
