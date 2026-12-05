#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>
#include <array>
#include <cmath>
#include <string>
#include <algorithm>

namespace SurgicalCore::Renderer {

// 32-bit packed RGBA color (8 bits per channel)
struct alignas(4) ColorRGBA8 {
    uint8_t r{0};
    uint8_t g{0};
    uint8_t b{0};
    uint8_t a{255};

    [[nodiscard]] constexpr bool operator==(const ColorRGBA8& other) const noexcept {
        return r == other.r && g == other.g && b == other.b && a == other.a;
    }
};

// 128-bit floating point RGBA color
struct ColorRGBA32F {
    float r{0.0f};
    float g{0.0f};
    float b{0.0f};
    float a{1.0f};

    [[nodiscard]] ColorRGBA8 to_rgba8() const noexcept {
        auto clamp_u8 = [](float val) -> uint8_t {
            if (val <= 0.0f) return 0;
            if (val >= 1.0f) return 255;
            return static_cast<uint8_t>(val * 255.0f + 0.5f);
        };
        return ColorRGBA8{clamp_u8(r), clamp_u8(g), clamp_u8(b), clamp_u8(a)};
    }
};

// 3D Vector for rendering coordinates
struct Vec3f {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    [[nodiscard]] constexpr Vec3f operator+(const Vec3f& o) const noexcept { return {x + o.x, y + o.y, z + o.z}; }
    [[nodiscard]] constexpr Vec3f operator-(const Vec3f& o) const noexcept { return {x - o.x, y - o.y, z - o.z}; }
    [[nodiscard]] constexpr Vec3f operator*(float s) const noexcept { return {x * s, y * s, z * s}; }
    [[nodiscard]] constexpr Vec3f operator/(float s) const noexcept { return {x / s, y / s, z / s}; }

    [[nodiscard]] float dot(const Vec3f& o) const noexcept { return x * o.x + y * o.y + z * o.z; }
    [[nodiscard]] Vec3f cross(const Vec3f& o) const noexcept {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    [[nodiscard]] float length() const noexcept { return std::sqrt(dot(*this)); }
    [[nodiscard]] Vec3f normalized() const noexcept {
        float l = length();
        return (l > 1e-6f) ? (*this / l) : Vec3f{0.0f, 0.0f, 1.0f};
    }
};

// Axis-Aligned Bounding Box (AABB) in micrometers (um)
struct BoundingBox3D {
    Vec3f min{0.0f, 0.0f, 0.0f};
    Vec3f max{0.0f, 0.0f, 0.0f};

    [[nodiscard]] bool ray_intersect(const Vec3f& ray_origin, const Vec3f& ray_dir,
                                     float& t_near, float& t_far) const noexcept {
        float tmin = (min.x - ray_origin.x) / (std::abs(ray_dir.x) > 1e-6f ? ray_dir.x : (ray_dir.x >= 0 ? 1e-6f : -1e-6f));
        float tmax = (max.x - ray_origin.x) / (std::abs(ray_dir.x) > 1e-6f ? ray_dir.x : (ray_dir.x >= 0 ? 1e-6f : -1e-6f));
        if (tmin > tmax) std::swap(tmin, tmax);

        float tymin = (min.y - ray_origin.y) / (std::abs(ray_dir.y) > 1e-6f ? ray_dir.y : (ray_dir.y >= 0 ? 1e-6f : -1e-6f));
        float tymax = (max.y - ray_origin.y) / (std::abs(ray_dir.y) > 1e-6f ? ray_dir.y : (ray_dir.y >= 0 ? 1e-6f : -1e-6f));
        if (tymin > tymax) std::swap(tymin, tymax);

        if ((tmin > tymax) || (tymin > tmax)) return false;
        if (tymin > tmin) tmin = tymin;
        if (tymax < tmax) tmax = tymax;

        float tzmin = (min.z - ray_origin.z) / (std::abs(ray_dir.z) > 1e-6f ? ray_dir.z : (ray_dir.z >= 0 ? 1e-6f : -1e-6f));
        float tzmax = (max.z - ray_origin.z) / (std::abs(ray_dir.z) > 1e-6f ? ray_dir.z : (ray_dir.z >= 0 ? 1e-6f : -1e-6f));
        if (tzmin > tzmax) std::swap(tzmin, tzmax);

        if ((tmin > tzmax) || (tzmin > tmax)) return false;
        if (tzmin > tmin) tmin = tzmin;
        if (tzmax < tmax) tmax = tzmax;

        t_near = tmin;
        t_far = tmax;
        return t_far >= std::max(0.0f, t_near);
    }
};

// Interactive surgical oblique slicing plane
struct SlicePlane {
    Vec3f normal{0.0f, 0.0f, 1.0f};  // Unit normal of cutting plane
    float distance_um{500.0f};        // Offset distance along normal (0 - 2000 um)
    bool enabled{true};               // When true, clips or isolates at this slice
    bool render_cross_section_only{false}; // When true, renders 2D en-face slice plane directly

    // Evaluates signed distance of point from plane
    [[nodiscard]] float signed_distance(const Vec3f& point) const noexcept {
        return point.dot(normal) - distance_um;
    }
};

// 3D Virtual Camera for Cockpit Viewports
struct Camera3D {
    Vec3f eye{0.0f, 0.0f, -1500.0f};
    Vec3f target{0.0f, 0.0f, 500.0f};
    Vec3f up{0.0f, 1.0f, 0.0f};
    float fov_y_degrees{45.0f};
    float near_plane_um{10.0f};
    float far_plane_um{10000.0f};
};

// Pseudocolor staining modes
enum class PseudocolorMode : uint8_t {
    DIGITAL_HE = 0,         // Pink Eosin (stroma) / Deep Violet Hematoxylin (nuclei)
    CONFOCAL_INVERTED = 1,  // High-contrast inverted green/white fluorescence
    OPTICAL_ATTENUATION = 2,// Depth-dependent scattering loss heat map
    OCT_GRAYSCALE = 3       // Classic linear log-dB optical backscatter
};

// Configuration for Viewport Render Loop
struct RenderConfig {
    uint32_t width{1920};
    uint32_t height{1080};
    float ray_step_size_um{1.2f};     // Matches 1.2 um LC-OCT isotropic resolution
    uint32_t max_steps_per_ray{2000};
    float early_termination_alpha{0.98f}; // Cut off ray when alpha reaches 98%
    PseudocolorMode color_mode{PseudocolorMode::DIGITAL_HE};
    bool enable_ai_margin_overlay{true};
    float ai_margin_opacity{0.65f};
    ColorRGBA8 background_color{18, 20, 24, 255}; // Dark cockpit slate
};

// Real-time Viewport Telemetry for 120 FPS Cockpit Verification
struct RenderTelemetry {
    float frame_time_ms{0.0f};
    float fps{0.0f};
    uint64_t rays_cast{0};
    uint64_t voxels_sampled{0};
    uint64_t early_terminated_rays{0};
    uint64_t culled_rays{0};
    uint32_t frame_drop_count{0};
    uint64_t timeline_semaphore_value{0};
};

// High-speed 4K Pinned Framebuffer
class Framebuffer {
public:
    Framebuffer() = default;
    Framebuffer(uint32_t w, uint32_t h)
        : width_(w), height_(h), pixels_(w * h, ColorRGBA8{0, 0, 0, 255}), depth_(w * h, 1e9f) {}

    void resize(uint32_t w, uint32_t h) {
        width_ = w;
        height_ = h;
        pixels_.assign(w * h, ColorRGBA8{0, 0, 0, 255});
        depth_.assign(w * h, 1e9f);
    }

    void clear(ColorRGBA8 clear_color) {
        std::fill(pixels_.begin(), pixels_.end(), clear_color);
        std::fill(depth_.begin(), depth_.end(), 1e9f);
    }

    [[nodiscard]] uint32_t width() const noexcept { return width_; }
    [[nodiscard]] uint32_t height() const noexcept { return height_; }
    [[nodiscard]] size_t pixel_count() const noexcept { return pixels_.size(); }

    [[nodiscard]] const ColorRGBA8* data() const noexcept { return pixels_.data(); }
    [[nodiscard]] ColorRGBA8* data() noexcept { return pixels_.data(); }

    [[nodiscard]] const float* depth_data() const noexcept { return depth_.data(); }
    [[nodiscard]] float* depth_data() noexcept { return depth_.data(); }

    inline void set_pixel(uint32_t x, uint32_t y, ColorRGBA8 color, float depth) noexcept {
        if (x < width_ && y < height_) {
            size_t idx = static_cast<size_t>(y) * width_ + x;
            pixels_[idx] = color;
            depth_[idx] = depth;
        }
    }

    [[nodiscard]] inline ColorRGBA8 get_pixel(uint32_t x, uint32_t y) const noexcept {
        if (x < width_ && y < height_) {
            return pixels_[static_cast<size_t>(y) * width_ + x];
        }
        return ColorRGBA8{0, 0, 0, 0};
    }

    [[nodiscard]] inline float get_depth(uint32_t x, uint32_t y) const noexcept {
        if (x < width_ && y < height_) {
            return depth_[static_cast<size_t>(y) * width_ + x];
        }
        return 1e9f;
    }

private:
    uint32_t width_{0};
    uint32_t height_{0};
    std::vector<ColorRGBA8> pixels_;
    std::vector<float> depth_;
};

} // namespace SurgicalCore::Renderer
