#include "stereo_triangulator.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Registration {

StereoTriangulator::StereoTriangulator(StereoCalibrationParams params)
    : calib_(params), calibrator_(params) {}

void StereoTriangulator::set_calibration(const StereoCalibrationParams& params) {
    calib_ = params;
    calibrator_.set_calibration(params);
}

StereoCalibrationParams StereoTriangulator::get_calibration() const noexcept {
    return calib_;
}

Point3D StereoTriangulator::triangulate_point(
    float u_left, float v_left, float u_right, float v_right) const {
    // Unwarp distorted pixel coordinates to ideal pinhole coordinates
    Point2D unwarped_L = calibrator_.undistort_pixel(Point2D{u_left, v_left});
    Point2D unwarped_R = calibrator_.undistort_pixel(Point2D{u_right, v_right});

    float disparity = unwarped_L.u - unwarped_R.u;
    if (disparity < 0.01f) {
        // Point at optical infinity or negative disparity
        return Point3D{0.0f, 0.0f, 1e6f};
    }

    // Depth Z = (f * B) / d
    float z_mm = (calib_.focal_length_px * calib_.baseline_mm) / disparity;

    // Optical projection
    float x_mm = ((unwarped_L.u - calib_.principal_point_x) * z_mm) / calib_.focal_length_px;
    float y_mm = ((unwarped_L.v - calib_.principal_point_y) * z_mm) / calib_.focal_length_px;

    return Point3D{x_mm, y_mm, z_mm};
}

bool StereoTriangulator::reconstruct_point_cloud(
    const uint8_t* left_img,
    const uint8_t* right_img,
    uint32_t width,
    uint32_t height,
    PointCloud3D& out_cloud) {
    if (!left_img || !right_img || width == 0 || height == 0) {
        return false;
    }

    out_cloud.vertices.clear();
    const uint32_t step = 16; // Grid step for 120 Hz real-time performance
    out_cloud.vertices.reserve((width / step) * (height / step));

    for (uint32_t y = step; y < height - step; y += step) {
        for (uint32_t x = step + 64; x < width - step; x += step) {
            uint8_t left_val = left_img[y * width + x];
            if (left_val < 30) continue; // Skip untextured background

            // 1D horizontal epipolar search along right scanline
            int best_d = -1;
            int min_diff = 10000;
            // Search disparity range [4, 320] pixels
            for (int d = 4; d <= 320 && (static_cast<int>(x) - d) >= 0; ++d) {
                uint8_t right_val = right_img[y * width + (x - d)];
                int diff = std::abs(static_cast<int>(left_val) - static_cast<int>(right_val));
                if (diff < min_diff) {
                    min_diff = diff;
                    best_d = d;
                }
            }

            if (best_d > 0 && min_diff < 30) {
                Point3D pt = triangulate_point(static_cast<float>(x), static_cast<float>(y),
                                               static_cast<float>(x - best_d), static_cast<float>(y));
                if (pt.z >= 50.0f && pt.z <= 2500.0f) {
                    PointCloudVertex v;
                    v.pos = pt;
                    v.normal = Vector3D{0.0f, 0.0f, -1.0f}; // Default towards camera
                    v.confidence = 1.0f - (static_cast<float>(min_diff) / 255.0f);
                    v.intensity = left_val;
                    out_cloud.vertices.push_back(v);
                }
            }
        }
    }

    return !out_cloud.vertices.empty();
}

} // namespace SurgicalCore::Registration
