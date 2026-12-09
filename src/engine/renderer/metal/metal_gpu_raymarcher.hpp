#pragma once

#include "renderer_types.hpp"
#include "svo_volume.hpp"

#include <cstdint>
#include <memory>
#include <string>

namespace SurgicalCore::Renderer::Metal {

enum class ModalityPalette : uint32_t {
    OCT_LASER              = 0, // Digital H&E / high-contrast warm gold-violet scattering
    ULTRASOUND_HIFU        = 1, // Crisp acoustic B-mode grayscale + thermal focal zone glow
    NIR_FLUORESCENCE_ROBOT = 2, // Anatomical tissue + bright emerald/cyan ICG/5-ALA emission
    IVUS_ECG_IRE           = 3  // Vascular lumen cross-section + electric pulsed-field iso-contours
};

struct MetalRaymarchParams {
    Camera3D     camera{};
    SlicePlane   slice_plane{};
    RenderConfig render_config{};

    uint32_t modality_palette{0};
    bool     use_modality_palette{false};

    bool     enable_sdf_shells{false};
    float    safety_floor_um{500.0f};
    float    min_sdf_um{1000.0f};
    uint32_t armed_state{0}; // 0 = STANDBY, 1 = ARMED, 2 = ALERT
    float    time_phase{0.0f};
    bool     write_depth_buffer{false};
};

struct MetalMprSliceParams {
    uint32_t   width{1280};
    uint32_t   height{720};
    uint32_t   plane_axis{0}; // 0 = Axial (XY@Z), 1 = Coronal (XZ@Y), 2 = Sagittal (YZ@X)
    float      slice_norm{0.50f};
    float      crosshair_u_norm{0.50f};
    float      crosshair_v_norm{0.50f};
    uint32_t   modality_palette{0};
    bool       enable_sdf_rings{true};
    float      safety_floor_um{500.0f};
    float      min_sdf_um{1000.0f};
    uint32_t   armed_state{0};
    float      time_phase{0.0f};
    ColorRGBA8 background_color{8, 15, 30, 255};
};

/**
 * @brief Hardware Apple Metal GPU Compute 3D Volume + Translucent Glowing d_SDF Safety-Shell Raymarcher.
 *
 * Compiles Metal Shading Language (.metal) compute kernels directly onto MTLCreateSystemDefaultDevice()
 * using zero-copy MTLResourceStorageModeShared unified-memory buffers:
 *   - Kernel A: sc_raymarch_volume_and_sdf_shells (3D trilinear volume + d_SDF=0 & d_SDF=safety_floor_um Fresnel shells)
 *   - Kernel B: sc_render_mpr_slice_with_sdf_rings (Axial/Coronal/Sagittal MPR + glowing anti-aliased d_SDF contour rings)
 */
class MetalGpuRaymarcher {
public:
    MetalGpuRaymarcher();
    ~MetalGpuRaymarcher();

    MetalGpuRaymarcher(const MetalGpuRaymarcher&) = delete;
    MetalGpuRaymarcher& operator=(const MetalGpuRaymarcher&) = delete;

    [[nodiscard]] bool is_available() const noexcept;
    [[nodiscard]] bool is_unified_memory() const noexcept;
    [[nodiscard]] std::string device_name() const;
    [[nodiscard]] std::string formatted_backend_label() const;
    [[nodiscard]] double last_gpu_execution_ms() const noexcept;
    [[nodiscard]] uint64_t volume_upload_count() const noexcept;
    [[nodiscard]] uint64_t sdf_upload_count() const noexcept;

    /// Uploads SVOVolume into cached unified-memory GPU buffer (skips copy when generation ID is unchanged).
    bool upload_svo_volume(const SurgicalCore::Reconstruction::SVOVolume& volume);

    /// Uploads contiguous XYZ-ordered float intensity volume (idx = (z*h + y)*w + x), cached by generation_id.
    bool upload_xyz_volume(
        const float* voxels_xyz,
        uint32_t width,
        uint32_t height,
        uint32_t depth,
        Vec3f pitch_um,
        uint64_t generation_id);

    /// Uploads contiguous XYZ-ordered 3D signed-distance field in micrometers (d_SDF <= 0 inside core, > 0 outside).
    bool upload_sdf_um_volume(
        const float* sdf_um_xyz,
        uint32_t width,
        uint32_t height,
        uint32_t depth,
        uint64_t generation_id);

    void clear_sdf_volume() noexcept;

    /// Dispatches Kernel A (sc_raymarch_volume_and_sdf_shells) into a Renderer::Framebuffer.
    bool dispatch_raymarch(
        const MetalRaymarchParams& params,
        Framebuffer& out_framebuffer,
        double* out_gpu_ms = nullptr);

    /// Dispatches Kernel A directly into a packed RGBA8 pixel buffer (width * height * 4 bytes).
    bool dispatch_raymarch_rgba8(
        const MetalRaymarchParams& params,
        uint8_t* out_rgba8,
        double* out_gpu_ms = nullptr);

    /// Dispatches Kernel B (sc_render_mpr_slice_with_sdf_rings) directly into a packed RGBA8 pixel buffer.
    bool dispatch_mpr_slice_rgba8(
        const MetalMprSliceParams& params,
        uint8_t* out_rgba8,
        double* out_gpu_ms = nullptr);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace SurgicalCore::Renderer::Metal
