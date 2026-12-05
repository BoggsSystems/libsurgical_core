#include <iostream>
#include <cassert>
#include <cmath>
#include <vector>
#include <chrono>

#include "registration_types.hpp"
#include "registration_interface.hpp"
#include "registration_factory.hpp"
#include "stereo_triangulator.hpp"
#include "camera_calibrator.hpp"
#include "optical_marker_detector.hpp"
#include "hand_eye_calibrator.hpp"
#include "spatial_registration_engine.hpp"

// HAL
#include "stereo_camera_interface.hpp"
#include "virtual_stereo_camera.hpp"

using namespace SurgicalCore::Registration;
using namespace SurgicalCore::HAL;

void test_zhang_camera_lens_distortion() {
    std::cout << "[Test 1] Zhang Camera Lens Distortion & Inverse Unwarping Precision...\n";

    StereoCalibrationParams params;
    params.focal_length_px = 1200.0f;
    params.principal_point_x = 960.0f;
    params.principal_point_y = 540.0f;
    params.baseline_mm = 40.0f;
    // Radial and tangential lens distortion
    params.k1 = -0.045f;
    params.k2 =  0.003f;
    params.k3 = -0.0002f;
    params.p1 =  0.0004f;
    params.p2 = -0.0003f;

    CameraCalibrator calibrator(params);

    // 1. Test 3D forward projection with distortion
    Point3D pt3d{15.0f, -10.0f, 180.0f}; // mm in camera frame
    Point2D distorted_px = calibrator.project_to_pixel(pt3d);

    std::cout << "  - 3D Point: [" << pt3d.x << ", " << pt3d.y << ", " << pt3d.z << "] mm\n";
    std::cout << "  - Distorted 2D Pixel: (" << distorted_px.u << ", " << distorted_px.v << ") px\n";

    // 2. Test Newton-Raphson inverse undistortion
    Point2D undistorted_px = calibrator.undistort_pixel(distorted_px);
    Point2D redistorted_px = calibrator.distort_pixel(undistorted_px);

    float roundtrip_err = std::sqrt(
        (redistorted_px.u - distorted_px.u) * (redistorted_px.u - distorted_px.u) +
        (redistorted_px.v - distorted_px.v) * (redistorted_px.v - distorted_px.v)
    );

    std::cout << "  - Undistorted Ideal Pixel: (" << undistorted_px.u << ", " << undistorted_px.v << ") px\n";
    std::cout << "  - Inversion Round-trip Error: " << roundtrip_err << " px\n";

    assert(roundtrip_err < 0.05f && "Lens undistortion roundtrip error must be < 0.05 pixels!");

    // 3. Reprojection error over 3D calibration grid
    std::vector<Point3D> grid_3d;
    std::vector<Point2D> grid_2d;
    for (float x = -20.0f; x <= 20.0f; x += 10.0f) {
        for (float y = -15.0f; y <= 15.0f; y += 10.0f) {
            Point3D p{x, y, 160.0f};
            grid_3d.push_back(p);
            grid_2d.push_back(calibrator.project_to_pixel(p));
        }
    }

    float rms_reproj = calibrator.compute_reprojection_error(grid_3d, grid_2d);
    std::cout << "  - RMS Reprojection Error: " << rms_reproj << " px (Target: <0.1 px)\n";
    assert(rms_reproj < 0.05f);

    std::cout << "[Test 1 PASSED]\n\n";
}

void test_optical_marker_detection_subpixel() {
    std::cout << "[Test 2] Optical Fiducial Detection & Sub-Pixel Moment Extraction...\n";

    constexpr uint32_t width = 1920;
    constexpr uint32_t height = 1080;
    std::vector<uint8_t> image(width * height, 20); // Dark background

    // Known ground truth sub-pixel positions of 4 fiducials in raster scan order
    const Point2D gt_centers[4] = {
        {650.35f, 380.25f},  // Top-Left
        {1270.80f, 380.60f}, // Top-Right
        {650.10f, 699.85f},  // Bottom-Left
        {1270.40f, 700.10f}  // Bottom-Right
    };

    // Render solid bright circular discs (radius 6 px) with anti-aliased gradient centered at gt_centers
    for (int i = 0; i < 4; ++i) {
        const int cu = static_cast<int>(std::round(gt_centers[i].u));
        const int cv = static_cast<int>(std::round(gt_centers[i].v));
        for (int py = cv - 8; py <= cv + 8; ++py) {
            for (int px = cu - 8; px <= cu + 8; ++px) {
                float dx = static_cast<float>(px) - gt_centers[i].u;
                float dy = static_cast<float>(py) - gt_centers[i].v;
                float dist = std::sqrt(dx * dx + dy * dy);
                if (dist <= 6.0f) {
                    float val = 255.0f * (1.0f - dist / 7.0f);
                    image[py * width + px] = static_cast<uint8_t>(std::clamp(val, 0.0f, 255.0f));
                }
            }
        }
    }

    OpticalMarkerDetector detector;
    auto detected = detector.detect_circular_markers(image.data(), width, height, 120, 8);

    std::cout << "  - Expected markers: 4, Detected: " << detected.size() << "\n";
    assert(detected.size() == 4 && "Must detect exactly 4 circular fiducial markers!");

    for (size_t i = 0; i < detected.size(); ++i) {
        float err_u = std::abs(detected[i].center.u - gt_centers[i].u);
        float err_v = std::abs(detected[i].center.v - gt_centers[i].v);
        float dist_err = std::sqrt(err_u * err_u + err_v * err_v);

        std::cout << "  - Marker " << detected[i].id << ": Detected=("
                  << detected[i].center.u << ", " << detected[i].center.v
                  << ") px, Error=" << dist_err << " px\n";

        assert(dist_err < 0.25f && "Sub-pixel localization error must be < 0.25 pixels!");
    }

    // Test square marker detection (4 corners)
    auto square_detected = detector.detect_square_markers(image.data(), width, height, 120);
    assert(square_detected.size() == 4);
    assert(square_detected[0].is_corner_detected);
    std::cout << "  - Square Marker Corners Fitted: Top-Left=("
              << square_detected[0].corners[0].u << ", " << square_detected[0].corners[0].v << ") px\n";

    std::cout << "[Test 2 PASSED]\n\n";
}

void test_stereo_epipolar_matching_and_triangulation() {
    std::cout << "[Test 3] Stereo Epipolar Matching & 3D Depth Triangulation...\n";

    constexpr uint32_t width = 1920;
    constexpr uint32_t height = 1080;
    std::vector<uint8_t> left_img(width * height, 20);
    std::vector<uint8_t> right_img(width * height, 20);

    StereoCalibrationParams calib;
    calib.focal_length_px = 1200.0f;
    calib.baseline_mm = 40.0f;
    calib.principal_point_x = 960.0f;
    calib.principal_point_y = 540.0f;
    calib.k1 = -0.02f; // Slight barrel distortion

    // 4 ground truth 3D points in surgical field (raster scan order)
    const Point3D gt_3d[4] = {
        {-12.0f, -10.0f, 160.0f}, // Top-Left
        { 12.0f, -10.0f, 160.0f}, // Top-Right
        {-12.0f,  10.0f, 160.0f}, // Bottom-Left
        { 12.0f,  10.0f, 160.0f}  // Bottom-Right
    };

    CameraCalibrator calibrator(calib);

    // Render into left and right images
    for (int i = 0; i < 4; ++i) {
        Point2D pL = calibrator.project_to_pixel(gt_3d[i], false);
        Point2D pR = calibrator.project_to_pixel(gt_3d[i], true);

        // Draw discs
        for (int dy = -6; dy <= 6; ++dy) {
            for (int dx = -6; dx <= 6; ++dx) {
                if (dx * dx + dy * dy <= 25) {
                    left_img[(static_cast<int>(std::round(pL.v)) + dy) * width + (static_cast<int>(std::round(pL.u)) + dx)] = 250;
                    right_img[(static_cast<int>(std::round(pR.v)) + dy) * width + (static_cast<int>(std::round(pR.u)) + dx)] = 250;
                }
            }
        }
    }

    OpticalMarkerDetector detector;
    auto left_markers = detector.detect_circular_markers(left_img.data(), width, height, 180);
    auto right_markers = detector.detect_circular_markers(right_img.data(), width, height, 180);

    auto matches = detector.match_stereo_markers(left_markers, right_markers);
    std::cout << "  - Stereo Pairs Matched: " << matches.size() << " / 4\n";
    assert(matches.size() == 4);

    StereoTriangulator triangulator(calib);
    for (size_t i = 0; i < matches.size(); ++i) {
        Point3D recon = triangulator.triangulate_point(
            matches[i].first.center.u, matches[i].first.center.v,
            matches[i].second.center.u, matches[i].second.center.v
        );

        float error_mm = recon.distance_to(gt_3d[i]);
        std::cout << "  - Point " << i << ": Reconstructed=["
                  << recon.x << ", " << recon.y << ", " << recon.z << "] mm, "
                  << "Ground Truth=[" << gt_3d[i].x << ", " << gt_3d[i].y << ", " << gt_3d[i].z << "] mm, "
                  << "3D Error=" << error_mm * 1000.0f << " um\n";

        assert(error_mm < 0.15f && "Stereo triangulation error must be < 150 um!");
    }

    std::cout << "[Test 3 PASSED]\n\n";
}

void test_hand_eye_calibration_ax_xb() {
    std::cout << "[Test 4] Hand-Eye Calibration (Tsai-Lenz AX = XB Solver)...\n";

    // Known Ground Truth Hand-Eye Transformation X:
    // 20 degree rotation around Z, 10 degree around X, translation: [25.0, -15.0, 50.0] mm
    const float angle_z = 20.0f * 3.14159265f / 180.0f;
    const float cz = std::cos(angle_z), sz = std::sin(angle_z);

    Matrix4x4f X_gt = Matrix4x4f::identity();
    X_gt.m[0] = cz;  X_gt.m[1] = -sz; X_gt.m[2] = 0.0f; X_gt.m[3] = 25.0f;
    X_gt.m[4] = sz;  X_gt.m[5] = cz;  X_gt.m[6] = 0.0f; X_gt.m[7] = -15.0f;
    X_gt.m[8] = 0.0f; X_gt.m[9] = 0.0f; X_gt.m[10] = 1.0f; X_gt.m[11] = 50.0f;

    Matrix4x4f invX_gt = X_gt.inverse_rigid();

    // Generate 4 distinct spatial probe motions B_i
    std::vector<Matrix4x4f> B_motions;
    std::vector<Matrix4x4f> A_motions;

    const float angles[4] = {0.10f, -0.15f, 0.20f, -0.25f};
    const float dxs[4] = {5.0f, -3.0f, 4.0f, -6.0f};
    const float dys[4] = {2.0f,  4.0f, -5.0f,  3.0f};

    for (int i = 0; i < 4; ++i) {
        float c = std::cos(angles[i]);
        float s = std::sin(angles[i]);

        Matrix4x4f B = Matrix4x4f::identity();
        if (i % 2 == 0) {
            // Rotation around Y
            B.m[0] = c;  B.m[2] = s;  B.m[3] = dxs[i];
            B.m[8] = -s; B.m[10] = c; B.m[7] = dys[i];
        } else {
            // Rotation around X
            B.m[5] = c;  B.m[6] = -s; B.m[3] = dxs[i];
            B.m[9] = s;  B.m[10] = c; B.m[7] = dys[i];
        }
        B.m[11] = 1.5f;

        // Compute exact camera motion: A = X * B * X^-1
        Matrix4x4f A = X_gt * B * invX_gt;

        B_motions.push_back(B);
        A_motions.push_back(A);
    }

    HandEyeCalibrator calibrator;
    auto result = calibrator.solve_hand_eye(A_motions, B_motions);

    std::cout << "  - Calibration Converged: " << (result.converged ? "YES" : "NO") << "\n";
    std::cout << "  - Solved Translation: [" << result.X.m[3] << ", " << result.X.m[7] << ", " << result.X.m[11] << "] mm\n";
    std::cout << "  - Expected Translation: [" << X_gt.m[3] << ", " << X_gt.m[7] << ", " << X_gt.m[11] << "] mm\n";
    std::cout << "  - Consistency Error: " << result.translation_error_mm << " mm\n";

    assert(result.converged && "Hand-Eye calibration failed to converge!");
    assert(std::abs(result.X.m[3] - X_gt.m[3]) < 0.2f);
    assert(std::abs(result.X.m[7] - X_gt.m[7]) < 0.2f);
    assert(std::abs(result.X.m[11] - X_gt.m[11]) < 0.2f);
    assert(result.translation_error_mm < 0.1f);

    std::cout << "[Test 4 PASSED]\n\n";
}

void test_live_120hz_image_based_tracking_and_interlock() {
    std::cout << "[Test 5] Live 120 Hz Stereo Image Tracking & Motion Interlock...\n";

    VirtualStereoCamera camera;
    assert(camera.configure(1920, 1080, 120));
    assert(camera.start_streaming());

    SpatialRegistrationEngine engine;

    // Acquire and process 30 frames directly from virtual stereo camera pixel buffers
    StereoFrameView frame;
    uint32_t frames_processed = 0;

    for (int i = 0; i < 30; ++i) {
        if (camera.acquire_stereo_frame(frame, 50)) {
            assert(frame.left_image != nullptr);
            assert(frame.right_image != nullptr);
            assert(engine.update_tracking_frame(frame));
            frames_processed++;
        }
    }

    std::cout << "  - Live stereo frames processed: " << frames_processed << " / 30\n";
    assert(frames_processed >= 20);

    auto telem = engine.get_telemetry();
    std::cout << "  - Tracking latency: " << telem.tracking_latency_us << " us\n";
    std::cout << "  - Tracking error: " << telem.tracking_error_um << " um\n";
    std::cout << "  - Motion interlock tripped: " << (engine.is_motion_interlock_tripped() ? "YES" : "NO") << "\n";

    assert(!engine.is_motion_interlock_tripped() && "Interlock must be clear during smooth breathing motion!");
    assert(telem.tracking_latency_us < 8333.0f && "Tracking latency must support 120 Hz (< 8.33 ms)!");

    // Inject sudden patient motion displacement > 100 um (0.15 mm jerk)
    std::cout << "  - Injecting 150 um patient movement displacement...\n";
    camera.inject_motion_displacement(0.15f, 0.0f, 0.0f);

    // Acquire frame post-injection
    bool got_injected_frame = false;
    for (int attempt = 0; attempt < 5; ++attempt) {
        if (camera.acquire_stereo_frame(frame, 50)) {
            engine.update_tracking_frame(frame);
            if (engine.is_motion_interlock_tripped()) {
                got_injected_frame = true;
                break;
            }
        }
    }

    std::cout << "  - Motion displacement interlock tripped: "
              << (engine.is_motion_interlock_tripped() ? "YES (TRIPPED)" : "NO") << "\n";
    assert(got_injected_frame && engine.is_motion_interlock_tripped());

    camera.stop_streaming();
    std::cout << "[Test 5 PASSED]\n\n";
}

int main() {
    std::cout << "==================================================================\n"
              << "   SurgicalCore Stereo Camera Calibration & Hand-Eye Tracking Suite  \n"
              << "==================================================================\n\n";

    test_zhang_camera_lens_distortion();
    test_optical_marker_detection_subpixel();
    test_stereo_epipolar_matching_and_triangulation();
    test_hand_eye_calibration_ax_xb();
    test_live_120hz_image_based_tracking_and_interlock();

    std::cout << "==================================================================\n"
              << "   ALL STEREO CALIBRATION & TRACKING TESTS PASSED (100% SUCCESS)  \n"
              << "==================================================================\n";
    return 0;
}
