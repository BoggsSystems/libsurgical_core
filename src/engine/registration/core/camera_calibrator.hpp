#pragma once

#include "registration_types.hpp"
#include <vector>

namespace SurgicalCore::Registration {

class CameraCalibrator {
public:
    explicit CameraCalibrator(const StereoCalibrationParams& params = StereoCalibrationParams{});

    void set_calibration(const StereoCalibrationParams& params);
    [[nodiscard]] const StereoCalibrationParams& get_calibration() const noexcept { return calib_; }

    // Projects a 3D point in camera coordinates to distorted pixel coordinates
    [[nodiscard]] Point2D project_to_pixel(const Point3D& pt_camera, bool is_right_camera = false) const;

    // Removes lens distortion, mapping distorted pixel (u_d, v_d) to ideal pinhole pixel (u_u, v_u)
    [[nodiscard]] Point2D undistort_pixel(const Point2D& distorted_pt) const;

    // Distorts an ideal pinhole pixel (u_u, v_u) into distorted image plane coordinates (u_d, v_d)
    [[nodiscard]] Point2D distort_pixel(const Point2D& ideal_pt) const;

    // Computes Root-Mean-Square (RMS) reprojection error over an array of 3D-2D correspondences
    [[nodiscard]] float compute_reprojection_error(
        const std::vector<Point3D>& points_3d,
        const std::vector<Point2D>& points_2d,
        bool is_right_camera = false) const;

private:
    StereoCalibrationParams calib_;
};

} // namespace SurgicalCore::Registration
