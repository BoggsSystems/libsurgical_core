#include "camera_calibrator.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Registration {

CameraCalibrator::CameraCalibrator(const StereoCalibrationParams& params)
    : calib_(params) {}

void CameraCalibrator::set_calibration(const StereoCalibrationParams& params) {
    calib_ = params;
}

Point2D CameraCalibrator::project_to_pixel(const Point3D& pt_camera, bool is_right_camera) const {
    const float z = pt_camera.z;
    if (z <= 1e-4f) {
        return Point2D{calib_.principal_point_x, calib_.principal_point_y};
    }

    // Baseline offset for right camera in horizontal canonical stereo
    const float x_offset = is_right_camera ? -calib_.baseline_mm : 0.0f;
    const float xn = (pt_camera.x + x_offset) / z;
    const float yn = pt_camera.y / z;

    const float r2 = xn * xn + yn * yn;
    const float r4 = r2 * r2;
    const float r6 = r4 * r2;

    // Zhang radial distortion
    const float radial = 1.0f + calib_.k1 * r2 + calib_.k2 * r4 + calib_.k3 * r6;

    // Tangential distortion
    const float dx = 2.0f * calib_.p1 * xn * yn + calib_.p2 * (r2 + 2.0f * xn * xn);
    const float dy = calib_.p1 * (r2 + 2.0f * yn * yn) + 2.0f * calib_.p2 * xn * yn;

    const float xd = xn * radial + dx;
    const float yd = yn * radial + dy;

    return Point2D{
        calib_.focal_length_px * xd + calib_.principal_point_x,
        calib_.focal_length_px * yd + calib_.principal_point_y
    };
}

Point2D CameraCalibrator::distort_pixel(const Point2D& ideal_pt) const {
    const float xn = (ideal_pt.u - calib_.principal_point_x) / calib_.focal_length_px;
    const float yn = (ideal_pt.v - calib_.principal_point_y) / calib_.focal_length_px;

    const float r2 = xn * xn + yn * yn;
    const float r4 = r2 * r2;
    const float r6 = r4 * r2;

    const float radial = 1.0f + calib_.k1 * r2 + calib_.k2 * r4 + calib_.k3 * r6;
    const float dx = 2.0f * calib_.p1 * xn * yn + calib_.p2 * (r2 + 2.0f * xn * xn);
    const float dy = calib_.p1 * (r2 + 2.0f * yn * yn) + 2.0f * calib_.p2 * xn * yn;

    const float xd = xn * radial + dx;
    const float yd = yn * radial + dy;

    return Point2D{
        calib_.focal_length_px * xd + calib_.principal_point_x,
        calib_.focal_length_px * yd + calib_.principal_point_y
    };
}

Point2D CameraCalibrator::undistort_pixel(const Point2D& distorted_pt) const {
    if (std::abs(calib_.k1) < 1e-7f && std::abs(calib_.k2) < 1e-7f &&
        std::abs(calib_.k3) < 1e-7f && std::abs(calib_.p1) < 1e-7f &&
        std::abs(calib_.p2) < 1e-7f) {
        return distorted_pt;
    }

    const float xd = (distorted_pt.u - calib_.principal_point_x) / calib_.focal_length_px;
    const float yd = (distorted_pt.v - calib_.principal_point_y) / calib_.focal_length_px;

    // Iterative Newton-Raphson unwarping
    float x = xd;
    float y = yd;

    for (int iter = 0; iter < 8; ++iter) {
        const float r2 = x * x + y * y;
        const float r4 = r2 * r2;
        const float r6 = r4 * r2;

        const float radial = 1.0f + calib_.k1 * r2 + calib_.k2 * r4 + calib_.k3 * r6;
        const float dx = 2.0f * calib_.p1 * x * y + calib_.p2 * (r2 + 2.0f * x * x);
        const float dy = calib_.p1 * (r2 + 2.0f * y * y) + 2.0f * calib_.p2 * x * y;

        x = (xd - dx) / radial;
        y = (yd - dy) / radial;
    }

    return Point2D{
        x * calib_.focal_length_px + calib_.principal_point_x,
        y * calib_.focal_length_px + calib_.principal_point_y
    };
}

float CameraCalibrator::compute_reprojection_error(
    const std::vector<Point3D>& points_3d,
    const std::vector<Point2D>& points_2d,
    bool is_right_camera) const {
    if (points_3d.empty() || points_3d.size() != points_2d.size()) {
        return 0.0f;
    }

    float total_sq_err = 0.0f;
    for (size_t i = 0; i < points_3d.size(); ++i) {
        const Point2D proj = project_to_pixel(points_3d[i], is_right_camera);
        const float du = proj.u - points_2d[i].u;
        const float dv = proj.v - points_2d[i].v;
        total_sq_err += (du * du + dv * dv);
    }

    return std::sqrt(total_sq_err / static_cast<float>(points_3d.size()));
}

} // namespace SurgicalCore::Registration
