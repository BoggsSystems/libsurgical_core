#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>
#include <array>
#include <cmath>
#include <string>
#include <algorithm>

namespace SurgicalCore::Registration {

// 3D Point in space (mm or um)
struct Point3D {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    [[nodiscard]] constexpr bool operator==(const Point3D& o) const noexcept {
        return std::abs(x - o.x) < 1e-5f && std::abs(y - o.y) < 1e-5f && std::abs(z - o.z) < 1e-5f;
    }

    [[nodiscard]] constexpr Point3D operator+(const Point3D& o) const noexcept { return {x + o.x, y + o.y, z + o.z}; }
    [[nodiscard]] constexpr Point3D operator-(const Point3D& o) const noexcept { return {x - o.x, y - o.y, z - o.z}; }
    [[nodiscard]] constexpr Point3D operator*(float s) const noexcept { return {x * s, y * s, z * s}; }
    [[nodiscard]] constexpr Point3D operator/(float s) const noexcept { return {x / s, y / s, z / s}; }

    [[nodiscard]] float distance_to(const Point3D& o) const noexcept {
        float dx = x - o.x;
        float dy = y - o.y;
        float dz = z - o.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }
};

using Vector3D = Point3D;

// Quaternion for 3D spatial rotation representation
struct Quaternionf {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
    float w{1.0f};

    [[nodiscard]] float norm() const noexcept {
        return std::sqrt(x * x + y * y + z * z + w * w);
    }

    [[nodiscard]] Quaternionf normalized() const noexcept {
        float n = norm();
        return (n > 1e-6f) ? Quaternionf{x / n, y / n, z / n, w / n} : Quaternionf{0.0f, 0.0f, 0.0f, 1.0f};
    }
};

// 4x4 Homogeneous Transformation Matrix
struct Matrix4x4f {
    std::array<float, 16> m{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };

    static Matrix4x4f identity() noexcept {
        return Matrix4x4f{};
    }

    static Matrix4x4f translation(float tx, float ty, float tz) noexcept {
        Matrix4x4f mat;
        mat.m[3] = tx;
        mat.m[7] = ty;
        mat.m[11] = tz;
        return mat;
    }

    static Matrix4x4f scale(float sx, float sy, float sz) noexcept {
        Matrix4x4f mat;
        mat.m[0] = sx;
        mat.m[5] = sy;
        mat.m[10] = sz;
        return mat;
    }

    [[nodiscard]] Point3D transform_point(const Point3D& p) const noexcept {
        float x = m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3];
        float y = m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7];
        float z = m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11];
        float w = m[12] * p.x + m[13] * p.y + m[14] * p.z + m[15];
        if (std::abs(w) > 1e-6f && std::abs(w - 1.0f) > 1e-5f) {
            x /= w; y /= w; z /= w;
        }
        return {x, y, z};
    }

    [[nodiscard]] Matrix4x4f operator*(const Matrix4x4f& o) const noexcept {
        Matrix4x4f res;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                float sum = 0.0f;
                for (int k = 0; k < 4; ++k) {
                    sum += m[r * 4 + k] * o.m[k * 4 + c];
                }
                res.m[r * 4 + c] = sum;
            }
        }
        return res;
    }

    [[nodiscard]] Matrix4x4f inverse_rigid() const noexcept {
        // Fast inversion for rigid body transform [R | t]
        // [R | t]^-1 = [R^T | -R^T * t]
        Matrix4x4f inv;
        // Transpose 3x3 rotation
        inv.m[0] = m[0]; inv.m[1] = m[4]; inv.m[2] = m[8];
        inv.m[4] = m[1]; inv.m[5] = m[5]; inv.m[6] = m[9];
        inv.m[8] = m[2]; inv.m[9] = m[6]; inv.m[10] = m[10];

        // -R^T * t
        float tx = m[3];
        float ty = m[7];
        float tz = m[11];
        inv.m[3] = -(inv.m[0] * tx + inv.m[1] * ty + inv.m[2] * tz);
        inv.m[7] = -(inv.m[4] * tx + inv.m[5] * ty + inv.m[6] * tz);
        inv.m[11] = -(inv.m[8] * tx + inv.m[9] * ty + inv.m[10] * tz);

        inv.m[12] = 0.0f; inv.m[13] = 0.0f; inv.m[14] = 0.0f; inv.m[15] = 1.0f;
        return inv;
    }
};

// 2D Pixel Coordinate
struct Point2D {
    float u{0.0f};
    float v{0.0f};

    [[nodiscard]] constexpr bool operator==(const Point2D& o) const noexcept {
        return std::abs(u - o.u) < 1e-4f && std::abs(v - o.v) < 1e-4f;
    }
};

// Intrinsic and extrinsic parameters of the stereo camera array (Zhang model)
struct StereoCalibrationParams {
    float focal_length_px{1200.0f};   // f_x and f_y (symmetric pixels)
    float principal_point_x{960.0f};  // Image center x
    float principal_point_y{540.0f};  // Image center y
    float baseline_mm{40.0f};         // Distance between optical centers (mm)
    float k1{0.0f};                   // Radial distortion coefficients
    float k2{0.0f};
    float k3{0.0f};
    float p1{0.0f};                   // Tangential distortion coefficients
    float p2{0.0f};
    uint32_t image_width{1920};
    uint32_t image_height{1080};
};

// 2D Optical Marker detection result
struct Marker2D {
    int32_t id{-1};                  // Fiducial ID (e.g., 0-3 for wound constellation)
    Point2D center;                  // Sub-pixel centroid
    std::array<Point2D, 4> corners{}; // Corner pixels for 2D square fiducials
    float diameter_px{0.0f};         // For circular fiducials
    float confidence{1.0f};
    bool is_corner_detected{false};
};

// 3D Optical Fiducial Target
struct OpticalFiducialTarget {
    int32_t id{-1};
    Point3D model_pos_mm;            // Ground truth model position (e.g. on surgical plate)
    Point3D camera_pos_mm;           // Triangulated position in camera coordinate space
    float reprojection_error_px{0.0f};
    bool tracked{false};
};

// Result of Hand-Eye Calibration (AX = XB)
struct HandEyeCalibrationResult {
    Matrix4x4f X{Matrix4x4f::identity()}; // Transformation from camera to OCT/galvo frame
    float rotation_error_deg{0.0f};
    float translation_error_mm{0.0f};
    bool converged{false};
};

// Reconstructed 3D Point Cloud sample
struct PointCloudVertex {
    Point3D pos;
    Vector3D normal;
    float confidence{1.0f}; // 0.0 to 1.0
    uint8_t intensity{255};
};

struct PointCloud3D {
    uint64_t timestamp_ns{0};
    uint64_t frame_index{0};
    std::vector<PointCloudVertex> vertices;
};

// Optimal Rigid 6-DoF Transform result
struct RigidTransform {
    Matrix4x4f matrix{Matrix4x4f::identity()};
    float scale{1.0f};
    float residual_rmse_um{0.0f};
    bool valid{false};
};

// Biomechanical elastic tissue parameters
struct BiomechanicalParams {
    float youngs_modulus_kpa{50.0f};      // Typical soft biological tissue: 10 - 150 kPa
    float poissons_ratio{0.48f};          // Nearly incompressible biological tissue
    float respiration_freq_hz{0.20f};     // 12 breaths / min = 0.20 Hz
    float regularizer_lambda{0.01f};      // Spline bending energy penalty
};

// Real-time tracking telemetry
struct RegistrationTelemetry {
    float tracking_rate_hz{120.0f};
    float tracking_latency_us{0.0f};
    float tracking_error_um{0.0f};        // Target < 100 um
    float rigid_rmse_um{0.0f};
    float nonrigid_rmse_um{0.0f};
    float current_motion_displacement_mm{0.0f};
    bool motion_trip_interlock{false};    // Tripped if displacement > 0.1 mm
    uint64_t total_frames_tracked{0};
};

} // namespace SurgicalCore::Registration
