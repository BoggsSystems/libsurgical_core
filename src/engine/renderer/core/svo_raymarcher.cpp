#include "svo_raymarcher.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Renderer {

SVORaymarcher::SVORaymarcher(PseudocolorShader shader)
    : shader_(shader) {}

ColorRGBA32F SVORaymarcher::march_ray(
    const Vec3f& ray_origin,
    const Vec3f& ray_dir,
    const SlicePlane& slice,
    const SurgicalCore::Reconstruction::SVOVolume& volume,
    float& hit_depth) {
    hit_depth = 1e9f;

    // 1. Compute Volume Bounding Box in micrometers
    const auto vox_size = volume.pitch_um();
    const float max_x = volume.width() * vox_size.x;
    const float max_y = volume.height() * vox_size.y;
    const float max_z = volume.depth() * vox_size.z;

    BoundingBox3D aabb{
        Vec3f{0.0f, 0.0f, 0.0f},
        Vec3f{max_x, max_y, max_z}
    };

    // 2. Ray-AABB Culling
    float t_near{0.0f};
    float t_far{0.0f};
    if (!aabb.ray_intersect(ray_origin, ray_dir, t_near, t_far)) {
        return ColorRGBA32F{0.0f, 0.0f, 0.0f, 0.0f};
    }

    t_near = std::max(0.0f, t_near);
    if (t_near >= t_far) {
        return ColorRGBA32F{0.0f, 0.0f, 0.0f, 0.0f};
    }

    // 3. Handle Slicing Plane
    if (slice.enabled) {
        float denom = slice.normal.dot(ray_dir);
        if (slice.render_cross_section_only) {
            // Intersect directly with the cutting plane
            if (std::abs(denom) < 1e-6f) {
                return ColorRGBA32F{0.0f, 0.0f, 0.0f, 0.0f};
            }
            float t_plane = (slice.distance_um - slice.normal.dot(ray_origin)) / denom;
            if (t_plane < t_near || t_plane > t_far) {
                return ColorRGBA32F{0.0f, 0.0f, 0.0f, 0.0f};
            }
            Vec3f hit_pt = ray_origin + ray_dir * t_plane;
            int vx = std::clamp(static_cast<int>(hit_pt.x / vox_size.x), 0, static_cast<int>(volume.width() - 1));
            int vy = std::clamp(static_cast<int>(hit_pt.y / vox_size.y), 0, static_cast<int>(volume.height() - 1));
            int vz = std::clamp(static_cast<int>(hit_pt.z / vox_size.z), 0, static_cast<int>(volume.depth() - 1));

            float db = volume.get_voxel(vx, vy, vz);
            ColorRGBA32F color = shader_.evaluate(db, hit_pt.z, color_mode_);
            color.a = 1.0f; // full opacity for planar slice
            hit_depth = t_plane;
            return color;
        } else {
            // Half-space clipping: only traverse where normal.dot(p) <= distance_um
            if (std::abs(denom) > 1e-6f) {
                float t_plane = (slice.distance_um - slice.normal.dot(ray_origin)) / denom;
                if (denom > 0.0f) {
                    // Ray travels towards positive half-space: clip far bound
                    t_far = std::min(t_far, t_plane);
                } else {
                    // Ray travels from positive half-space into valid half-space: clip near bound
                    t_near = std::max(t_near, t_plane);
                }
                if (t_near >= t_far) {
                    return ColorRGBA32F{0.0f, 0.0f, 0.0f, 0.0f};
                }
            } else if (slice.normal.dot(ray_origin) > slice.distance_um) {
                return ColorRGBA32F{0.0f, 0.0f, 0.0f, 0.0f};
            }
        }
    }

    // 4. Raymarching Loop with Front-to-Back Alpha Compositing & Early Ray Termination
    float accum_r = 0.0f;
    float accum_g = 0.0f;
    float accum_b = 0.0f;
    float accum_a = 0.0f;
    bool hit_recorded = false;

    float t = t_near;
    while (t < t_far) {
        Vec3f p = ray_origin + ray_dir * t;
        int vx = std::clamp(static_cast<int>(p.x / vox_size.x), 0, static_cast<int>(volume.width() - 1));
        int vy = std::clamp(static_cast<int>(p.y / vox_size.y), 0, static_cast<int>(volume.height() - 1));
        int vz = std::clamp(static_cast<int>(p.z / vox_size.z), 0, static_cast<int>(volume.depth() - 1));

        float db = volume.get_voxel(vx, vy, vz);
        if (db > 22.0f) { // Non-air voxel
            ColorRGBA32F sample_col = shader_.evaluate(db, p.z, color_mode_);

            if (!hit_recorded && sample_col.a > 0.10f) {
                hit_depth = t;
                hit_recorded = true;
            }

            float weight = (1.0f - accum_a) * sample_col.a;
            accum_r += sample_col.r * weight;
            accum_g += sample_col.g * weight;
            accum_b += sample_col.b * weight;
            accum_a += weight;

            // Early ray termination
            if (accum_a >= early_alpha_) {
                accum_a = 1.0f;
                break;
            }
        }

        t += step_size_um_;
    }

    return ColorRGBA32F{accum_r, accum_g, accum_b, accum_a};
}

} // namespace SurgicalCore::Renderer
