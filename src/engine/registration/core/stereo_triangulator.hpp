#pragma once

#include "registration_interface.hpp"
#include "camera_calibrator.hpp"

namespace SurgicalCore::Registration {

// Sub-pixel stereo depth triangulator and point cloud reconstructor
class StereoTriangulator : public IStereoTriangulator {
public:
    explicit StereoTriangulator(StereoCalibrationParams params = StereoCalibrationParams{});
    ~StereoTriangulator() override = default;

    void set_calibration(const StereoCalibrationParams& params) override;
    [[nodiscard]] StereoCalibrationParams get_calibration() const noexcept override;

    [[nodiscard]] Point3D triangulate_point(
        float u_left, float v_left, float u_right, float v_right) const override;

    bool reconstruct_point_cloud(
        const uint8_t* left_img,
        const uint8_t* right_img,
        uint32_t width,
        uint32_t height,
        PointCloud3D& out_cloud) override;

private:
    StereoCalibrationParams calib_;
    CameraCalibrator calibrator_;
};

} // namespace SurgicalCore::Registration
