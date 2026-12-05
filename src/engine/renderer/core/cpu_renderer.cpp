#include "cpu_renderer.hpp"

#include <cmath>
#include <algorithm>
#include <iostream>

#if defined(_OPENMP)
#include <omp.h>
#endif

namespace SurgicalCore::Renderer {

CPURenderer::CPURenderer(std::shared_ptr<IAsyncTimelineSynchronizer> synchronizer)
    : synchronizer_(synchronizer ? synchronizer : std::make_shared<AsyncTimelineSynchronizer>(0)),
      last_frame_time_(std::chrono::high_resolution_clock::now()) {
    raymarcher_.set_step_size(config_.ray_step_size_um);
    raymarcher_.set_color_mode(config_.color_mode);
    raymarcher_.set_early_termination_alpha(config_.early_termination_alpha);
}

void CPURenderer::set_camera(const Camera3D& camera) {
    camera_ = camera;
}

void CPURenderer::set_slice_plane(const SlicePlane& plane) {
    slice_plane_ = plane;
}

void CPURenderer::set_config(const RenderConfig& config) {
    config_ = config;
    raymarcher_.set_step_size(config_.ray_step_size_um);
    raymarcher_.set_color_mode(config_.color_mode);
    raymarcher_.set_early_termination_alpha(config_.early_termination_alpha);
}

void CPURenderer::bind_volume(const SurgicalCore::Reconstruction::SVOVolume& volume) {
    volume_ = &volume;
}

void CPURenderer::bind_margin_mesh(const SurgicalCore::AI::MarginMesh& mesh) {
    margin_mesh_ = mesh;
}

std::shared_ptr<IAsyncTimelineSynchronizer> CPURenderer::get_synchronizer() const noexcept {
    return synchronizer_;
}

RenderTelemetry CPURenderer::get_telemetry() const noexcept {
    return telemetry_;
}

bool CPURenderer::render_frame(Framebuffer& target) {
    if (!volume_) {
        return false;
    }

    auto start_time = std::chrono::high_resolution_clock::now();

    if (target.width() != config_.width || target.height() != config_.height) {
        target.resize(config_.width, config_.height);
    }
    target.clear(config_.background_color);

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

    uint64_t rays_cast_count = static_cast<uint64_t>(width) * height;

    // 2. Parallel Scanline Raymarching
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
                // Blend with background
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

    // 3. AI Margin Mesh Overlay Compositing
    if (config_.enable_ai_margin_overlay && !margin_mesh_.vertices.empty()) {
        render_margin_overlay(target, half_w, half_h, forward, right, up);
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

void CPURenderer::render_margin_overlay(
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

        // Splat a 3x3 footprint on screen
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                int sx = px + dx;
                int sy = py + dy;
                if (sx >= 0 && sx < static_cast<int>(width) && sy >= 0 && sy < static_cast<int>(height)) {
                    float cur_depth = target.get_depth(sx, sy);
                    // Depth test: overlay sits atop the surface
                    if (z_cam <= cur_depth + 25.0f) {
                        ColorRGBA8 base = target.get_pixel(sx, sy);
                        // Red danger indicator for tumor (prob >= 0.5), Green for clear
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
