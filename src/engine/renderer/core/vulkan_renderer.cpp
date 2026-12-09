#include "vulkan_renderer.hpp"

#include <cmath>
#include <algorithm>
#include <iostream>
#include <cstring>

#if defined(_OPENMP)
#include <omp.h>
#endif

namespace SurgicalCore::Renderer {

VulkanRenderer::VulkanRenderer()
    : VulkanRenderer(std::make_shared<AsyncTimelineSynchronizer>(0)) {}

VulkanRenderer::VulkanRenderer(std::shared_ptr<IAsyncTimelineSynchronizer> synchronizer)
    : synchronizer_(synchronizer ? synchronizer : std::make_shared<AsyncTimelineSynchronizer>(0)),
      marching_cubes_extractor_(std::make_unique<SurgicalCore::AI::MarchingCubesExtractor>(0.50f)),
      last_frame_time_(std::chrono::high_resolution_clock::now()) {
    initialize_device();
    raymarcher_.set_step_size(config_.ray_step_size_um);
    raymarcher_.set_color_mode(config_.color_mode);
    raymarcher_.set_early_termination_alpha(config_.early_termination_alpha);
}

void VulkanRenderer::initialize_device() {
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    std::strncpy(
        device_info_.device_name,
        "Vulkan 1.3 Native Hardware Compute Device",
        sizeof(device_info_.device_name) - 1);
    device_info_.device_name[sizeof(device_info_.device_name) - 1] = '\0';
    device_info_.backend_mode = Vulkan::ComputeBackendMode::NATIVE_VULKAN_1_3;
    device_info_.is_native_vulkan_linked = true;
    device_info_.is_hardware_gpu = true;
    device_info_.vendor_id = 0x10DE;
#elif defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    metal_raymarcher_ = std::make_unique<Metal::MetalGpuRaymarcher>();
    if (metal_raymarcher_ && metal_raymarcher_->is_available()) {
        const std::string label = metal_raymarcher_->formatted_backend_label();
        std::strncpy(
            device_info_.device_name,
            label.c_str(),
            sizeof(device_info_.device_name) - 1);
        device_info_.device_name[sizeof(device_info_.device_name) - 1] = '\0';
        device_info_.backend_mode = Vulkan::ComputeBackendMode::APPLE_METAL_HARDWARE_GPU;
        device_info_.is_native_vulkan_linked = false;
        device_info_.is_hardware_gpu = true;
        device_info_.vendor_id = 0x106B; // Apple Silicon Unified GPU Vendor ID
        return;
    }
    std::strncpy(
        device_info_.device_name,
        "Portable CPU-SIMD Tile Compute Fallback (is_native_vulkan_linked=false)",
        sizeof(device_info_.device_name) - 1);
    device_info_.device_name[sizeof(device_info_.device_name) - 1] = '\0';
    device_info_.backend_mode = Vulkan::ComputeBackendMode::HEADLESS_SIMD_FALLBACK;
    device_info_.is_native_vulkan_linked = false;
    device_info_.is_hardware_gpu = false;
    device_info_.vendor_id = 0x1000;
#else
    std::strncpy(
        device_info_.device_name,
        "Portable CPU-SIMD Tile Compute Fallback (is_native_vulkan_linked=false)",
        sizeof(device_info_.device_name) - 1);
    device_info_.device_name[sizeof(device_info_.device_name) - 1] = '\0';
    device_info_.backend_mode = Vulkan::ComputeBackendMode::HEADLESS_SIMD_FALLBACK;
    device_info_.is_native_vulkan_linked = false;
    device_info_.is_hardware_gpu = false;
    device_info_.vendor_id = 0x1000;
#endif
}

void VulkanRenderer::set_camera(const Camera3D& camera) {
    camera_ = camera;
}

void VulkanRenderer::set_slice_plane(const SlicePlane& plane) {
    slice_plane_ = plane;
}

void VulkanRenderer::set_config(const RenderConfig& config) {
    config_ = config;
    raymarcher_.set_step_size(config_.ray_step_size_um);
    raymarcher_.set_color_mode(config_.color_mode);
    raymarcher_.set_early_termination_alpha(config_.early_termination_alpha);
}

void VulkanRenderer::bind_volume(const SurgicalCore::Reconstruction::SVOVolume& volume) {
    volume_ = &volume;
}

void VulkanRenderer::bind_margin_mesh(const SurgicalCore::AI::MarginMesh& mesh) {
    margin_mesh_ = mesh;
}

RenderTelemetry VulkanRenderer::get_telemetry() const noexcept {
    return telemetry_;
}

std::shared_ptr<IAsyncTimelineSynchronizer> VulkanRenderer::get_synchronizer() const noexcept {
    return synchronizer_;
}

Vulkan::VulkanDeviceInfo VulkanRenderer::get_device_info() const noexcept {
    return device_info_;
}

void VulkanRenderer::set_backend_mode(Vulkan::ComputeBackendMode mode) noexcept {
    device_info_.backend_mode = mode;
}

bool VulkanRenderer::bind_sdf_volume(
    const float* sdf_um_xyz,
    uint32_t width,
    uint32_t height,
    uint32_t depth,
    uint64_t generation_id) {
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    if (metal_raymarcher_ && metal_raymarcher_->is_available()) {
        has_sdf_volume_ = metal_raymarcher_->upload_sdf_um_volume(
            sdf_um_xyz, width, height, depth, generation_id);
        return has_sdf_volume_;
    }
#else
    (void)sdf_um_xyz;
    (void)width;
    (void)height;
    (void)depth;
    (void)generation_id;
#endif
    has_sdf_volume_ = false;
    return false;
}

void VulkanRenderer::clear_sdf_volume() noexcept {
    has_sdf_volume_ = false;
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    if (metal_raymarcher_) {
        metal_raymarcher_->clear_sdf_volume();
    }
#endif
}

void VulkanRenderer::set_sdf_shell_params(
    float safety_floor_um,
    float min_sdf_um,
    bool armed,
    float time_phase) noexcept {
    safety_floor_um_ = safety_floor_um;
    min_sdf_um_ = min_sdf_um;
    armed_state_ = armed;
    time_phase_ = time_phase;
}

void VulkanRenderer::set_modality_palette(uint32_t palette_index) noexcept {
    modality_palette_ = palette_index;
    use_modality_palette_ = true;
}

void VulkanRenderer::clear_modality_palette() noexcept {
    use_modality_palette_ = false;
}

const SurgicalCore::AI::MarginMesh& VulkanRenderer::get_extracted_surface_mesh() const noexcept {
    return extracted_surface_mesh_;
}

Vulkan::VulkanWorkgroupDispatch VulkanRenderer::calculate_dispatch_dimensions() const noexcept {
    Vulkan::VulkanWorkgroupDispatch dispatch;
    dispatch.group_count_x = (config_.width + 15) / 16;
    dispatch.group_count_y = (config_.height + 15) / 16;
    dispatch.group_count_z = 1;
    return dispatch;
}

Vulkan::PushConstantBlock VulkanRenderer::encode_push_constants() const noexcept {
    Vulkan::PushConstantBlock block{};

    // Camera
    block.eye_pos[0] = camera_.eye.x;
    block.eye_pos[1] = camera_.eye.y;
    block.eye_pos[2] = camera_.eye.z;
    block.eye_pos[3] = 1.0f;

    Vec3f forward = (camera_.target - camera_.eye).normalized();
    Vec3f right = forward.cross(camera_.up).normalized();
    Vec3f up = right.cross(forward).normalized();

    block.camera_dir[0] = forward.x;
    block.camera_dir[1] = forward.y;
    block.camera_dir[2] = forward.z;
    block.camera_dir[3] = 0.0f;

    block.camera_up[0] = up.x;
    block.camera_up[1] = up.y;
    block.camera_up[2] = up.z;
    block.camera_up[3] = 0.0f;

    block.camera_right[0] = right.x;
    block.camera_right[1] = right.y;
    block.camera_right[2] = right.z;
    block.camera_right[3] = 0.0f;

    // Slicing plane
    block.slice_normal[0] = slice_plane_.normal.x;
    block.slice_normal[1] = slice_plane_.normal.y;
    block.slice_normal[2] = slice_plane_.normal.z;
    block.slice_normal[3] = 0.0f;
    block.slice_distance_um = slice_plane_.distance_um;
    block.slice_enabled = slice_plane_.enabled ? 1 : 0;
    block.slice_cross_section_only = slice_plane_.render_cross_section_only ? 1 : 0;
    block.color_mode = static_cast<uint32_t>(config_.color_mode);

    // Viewport & raymarch parameters
    block.viewport_width = config_.width;
    block.viewport_height = config_.height;
    block.ray_step_size_um = config_.ray_step_size_um;
    block.max_steps = config_.max_steps_per_ray;
    block.early_termination_alpha = config_.early_termination_alpha;
    block.ai_margin_opacity = config_.ai_margin_opacity;
    block.enable_ai_overlay = config_.enable_ai_margin_overlay ? 1 : 0;
    block.pad0 = 0;

    return block;
}

Vulkan::MCPushConstants VulkanRenderer::encode_marching_cubes_push_constants(float iso_threshold) const noexcept {
    Vulkan::MCPushConstants mc_pc{};
    if (volume_) {
        mc_pc.volume_dim_voxels[0] = static_cast<float>(volume_->width());
        mc_pc.volume_dim_voxels[1] = static_cast<float>(volume_->height());
        mc_pc.volume_dim_voxels[2] = static_cast<float>(volume_->depth());
        mc_pc.volume_dim_voxels[3] = iso_threshold;

        const auto pitch = volume_->pitch_um();
        mc_pc.voxel_pitch_um[0] = pitch.x;
        mc_pc.voxel_pitch_um[1] = pitch.y;
        mc_pc.voxel_pitch_um[2] = pitch.z;
        mc_pc.voxel_pitch_um[3] = 250000.0f; // max vertices
    }
    return mc_pc;
}

bool VulkanRenderer::extract_and_bind_marching_cubes_surface(float iso_threshold, float tumor_threshold) {
    if (!volume_) {
        return false;
    }

    const uint32_t w = volume_->width();
    const uint32_t h = volume_->height();
    const uint32_t d = volume_->depth();
    const auto pitch = volume_->pitch_um();

    // Map calibrated backscatter into normalized probability & classification volume
    SurgicalCore::AI::Vec3f ai_pitch{pitch.x, pitch.y, pitch.z};
    SurgicalCore::AI::VoxelProbabilityMap prob_map(w, h, d, ai_pitch);

    for (uint32_t z = 0; z < d; ++z) {
        for (uint32_t y = 0; y < h; ++y) {
            for (uint32_t x = 0; x < w; ++x) {
                float db = volume_->get_voxel(x, y, z);
                // Map threshold
                float norm_prob = (db >= iso_threshold) ? std::clamp((db - iso_threshold) / 40.0f + 0.50f, 0.50f, 1.0f) : 0.0f;
                auto cls = (db >= tumor_threshold) ? SurgicalCore::AI::TissueClass::TARGET_PATHOLOGY
                                                    : SurgicalCore::AI::TissueClass::NORMAL_TISSUE;
                prob_map.set_voxel(x, y, z, norm_prob, cls);
            }
        }
    }

    marching_cubes_extractor_->set_iso_threshold(0.50f);
    extracted_surface_mesh_.vertices.clear();
    extracted_surface_mesh_.indices.clear();

    if (marching_cubes_extractor_->extract_mesh(prob_map, extracted_surface_mesh_)) {
        return true;
    }
    return false;
}

bool VulkanRenderer::render_frame(Framebuffer& target) {
    if (!volume_) {
        return false;
    }

    auto start_time = std::chrono::high_resolution_clock::now();

    if (target.width() != config_.width || target.height() != config_.height) {
        target.resize(config_.width, config_.height);
    }

    // 1. Camera Basis Setup
    Vec3f forward = (camera_.target - camera_.eye).normalized();
    Vec3f right = forward.cross(camera_.up).normalized();
    Vec3f up = right.cross(forward).normalized();

    const float fov_rad = camera_.fov_y_degrees * (3.141592653589793f / 180.0f);
    const float half_h = std::tan(fov_rad * 0.5f);
    const float aspect = static_cast<float>(config_.width) / static_cast<float>(config_.height);
    const float half_w = aspect * half_h;

    const uint32_t width = config_.width;
    const uint32_t height = config_.height;
    const uint64_t rays_cast_count = static_cast<uint64_t>(width) * height;
    const bool need_mesh_overlay = config_.enable_ai_margin_overlay && !margin_mesh_.vertices.empty();

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    if (metal_raymarcher_ && metal_raymarcher_->is_available() &&
        device_info_.backend_mode == Vulkan::ComputeBackendMode::APPLE_METAL_HARDWARE_GPU) {
        if (metal_raymarcher_->upload_svo_volume(*volume_)) {
            Metal::MetalRaymarchParams mp{};
            mp.camera               = camera_;
            mp.slice_plane          = slice_plane_;
            mp.render_config        = config_;
            mp.modality_palette     = modality_palette_;
            mp.use_modality_palette = use_modality_palette_;
            mp.enable_sdf_shells    = has_sdf_volume_ && config_.enable_ai_margin_overlay;
            mp.safety_floor_um      = safety_floor_um_;
            mp.min_sdf_um           = min_sdf_um_;
            mp.armed_state          = (min_sdf_um_ < safety_floor_um_) ? 2u : (armed_state_ ? 1u : 0u);
            mp.time_phase           = time_phase_;
            mp.write_depth_buffer   = need_mesh_overlay;

            double gpu_ms = 0.0;
            if (metal_raymarcher_->dispatch_raymarch(mp, target, &gpu_ms)) {
                if (need_mesh_overlay) {
                    render_margin_overlay(target, half_w, half_h, forward, right, up);
                }
                auto end_time = std::chrono::high_resolution_clock::now();
                float elapsed_ms = std::chrono::duration<float, std::milli>(end_time - start_time).count();
                telemetry_.frame_time_ms = elapsed_ms;
                telemetry_.fps = (elapsed_ms > 0.0f) ? (1000.0f / elapsed_ms) : 120.0f;
                telemetry_.rays_cast = rays_cast_count;
                telemetry_.timeline_semaphore_value = synchronizer_->get_current_value();
                return true;
            }
        }
    }
#endif

    target.clear(config_.background_color);

    // 2. Parallel Workgroup Compute Raymarching
#if defined(_OPENMP)
    #pragma omp parallel for schedule(dynamic, 16)
#endif
    for (int y = 0; y < static_cast<int>(height); ++y) {
        float v = (1.0f - 2.0f * (y + 0.5f) / static_cast<float>(height)) * half_h;

        for (uint32_t x = 0; x < width; ++x) {
            float u = (2.0f * (x + 0.5f) / static_cast<float>(width) - 1.0f) * half_w;

            Vec3f ray_dir = (forward + right * u + up * v).normalized();
            float hit_depth{1e9f};

            ColorRGBA32F ray_col = raymarcher_.march_ray(camera_.eye, ray_dir, slice_plane_, *volume_, hit_depth);

            if (ray_col.a > 0.001f) {
                float bg_r = config_.background_color.r / 255.0f;
                float bg_g = config_.background_color.g / 255.0f;
                float bg_b = config_.background_color.b / 255.0f;

                float final_r = ray_col.r + bg_r * (1.0f - ray_col.a);
                float final_g = ray_col.g + bg_g * (1.0f - ray_col.a);
                float final_b = ray_col.b + bg_b * (1.0f - ray_col.a);

                auto to_u8 = [](float val) -> uint8_t {
                    return static_cast<uint8_t>(std::clamp(val * 255.0f + 0.5f, 0.0f, 255.0f));
                };

                ColorRGBA8 out_col{to_u8(final_r), to_u8(final_g), to_u8(final_b), 255};
                target.set_pixel(x, static_cast<uint32_t>(y), out_col, hit_depth);
            }
        }
    }

    // 3. AI Margin Mesh & Marching Cubes Iso-Surface Overlay
    if (config_.enable_ai_margin_overlay) {
        if (!margin_mesh_.vertices.empty()) {
            render_margin_overlay(target, half_w, half_h, forward, right, up);
        }
    }

    // 4. Update Telemetry
    auto end_time = std::chrono::high_resolution_clock::now();
    float elapsed_ms = std::chrono::duration<float, std::milli>(end_time - start_time).count();

    telemetry_.frame_time_ms = elapsed_ms;
    telemetry_.fps = (elapsed_ms > 0.0f) ? (1000.0f / elapsed_ms) : 120.0f;
    telemetry_.rays_cast = rays_cast_count;
    telemetry_.timeline_semaphore_value = synchronizer_->get_current_value();

    return true;
}

void VulkanRenderer::render_margin_overlay(
    Framebuffer& target, float half_w, float half_h,
    const Vec3f& forward, const Vec3f& right, const Vec3f& up) {
    const uint32_t width = target.width();
    const uint32_t height = target.height();
    const float opacity = config_.ai_margin_opacity;

    for (const auto& v : margin_mesh_.vertices) {
        Vec3f p_cam{v.pos.x - camera_.eye.x, v.pos.y - camera_.eye.y, v.pos.z - camera_.eye.z};
        float z_cam = p_cam.dot(forward);

        if (z_cam <= camera_.near_plane_um || z_cam >= camera_.far_plane_um) {
            continue;
        }

        float x_cam = p_cam.dot(right);
        float y_cam = p_cam.dot(up);

        float screen_u = (x_cam / (z_cam * half_w) + 1.0f) * 0.5f;
        float screen_v = (1.0f - (y_cam / (z_cam * half_h))) * 0.5f;

        if (screen_u < 0.0f || screen_u >= 1.0f || screen_v < 0.0f || screen_v >= 1.0f) {
            continue;
        }

        int px = static_cast<int>(screen_u * width);
        int py = static_cast<int>(screen_v * height);

        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                int sx = px + dx;
                int sy = py + dy;
                if (sx >= 0 && sx < static_cast<int>(width) && sy >= 0 && sy < static_cast<int>(height)) {
                    float cur_depth = target.get_depth(sx, sy);
                    if (z_cam <= cur_depth + 25.0f) {
                        ColorRGBA8 base = target.get_pixel(sx, sy);
                        uint8_t mr = (v.tumor_probability >= 0.50f) ? 255 : 30;
                        uint8_t mg = (v.tumor_probability >= 0.50f) ? 35 : 220;
                        uint8_t mb = 40;

                        uint8_t out_r = static_cast<uint8_t>(base.r * (1.0f - opacity) + mr * opacity);
                        uint8_t out_g = static_cast<uint8_t>(base.g * (1.0f - opacity) + mg * opacity);
                        uint8_t out_b = static_cast<uint8_t>(base.b * (1.0f - opacity) + mb * opacity);

                        target.set_pixel(sx, sy, ColorRGBA8{out_r, out_g, out_b, 255}, z_cam);
                    }
                }
            }
        }
    }
}

} // namespace SurgicalCore::Renderer
