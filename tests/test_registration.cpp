#include "registration_types.hpp"
#include "registration_interface.hpp"
#include "registration_factory.hpp"
#include "stereo_triangulator.hpp"
#include "rigid_matrix_solver.hpp"
#include "biomechanical_deformation_solver.hpp"
#include "coordinate_transformer.hpp"
#include "spatial_registration_engine.hpp"

// Phase 3 HAL and Phase 5 AI
#include "stereo_camera_interface.hpp"
#include "segmentation_types.hpp"

#include <iostream>
#include <cassert>
#include <cmath>
#include <vector>

using namespace SurgicalCore::Registration;
using namespace SurgicalCore::HAL;
using namespace SurgicalCore::AI;

void test_stereo_triangulation() {
    std::cout << "[TEST] Stereo Camera Depth Triangulation Precision...\n";
    StereoCalibrationParams calib;
    calib.focal_length_px = 1200.0f;
    calib.baseline_mm = 40.0f;
    calib.principal_point_x = 960.0f;
    calib.principal_point_y = 540.0f;

    StereoTriangulator triangulator(calib);

    // Target point at X = 3.333 mm, Y = 0.0 mm, Z = 200.0 mm
    // Disparity d = (f * B) / Z = (1200 * 40) / 200 = 240 px
    float u_L = 980.0f;
    float v_L = 540.0f;
    float u_R = 740.0f;
    float v_R = 540.0f;

    Point3D pt = triangulator.triangulate_point(u_L, v_L, u_R, v_R);
    std::cout << "       -> Triangulated: X=" << pt.x << " mm, Y=" << pt.y << " mm, Z=" << pt.z << " mm\n";

    assert(std::abs(pt.z - 200.0f) < 1e-4f);
    assert(std::abs(pt.x - 3.333333f) < 1e-4f);
    assert(std::abs(pt.y - 0.0f) < 1e-4f);

    // Test Point Cloud Reconstruction from synthetic buffers
    std::vector<uint8_t> left_img(1920 * 1080, 0);
    std::vector<uint8_t> right_img(1920 * 1080, 0);

    // Draw high-contrast synthetic textured fiducial marker with 96 px disparity (Z = 500 mm)
    for (int y = 480; y < 560; ++y) {
        for (int x = 800; x < 960; ++x) {
            uint8_t val = static_cast<uint8_t>((x * 37 + y * 19) % 180 + 60);
            left_img[y * 1920 + x] = val;
            right_img[y * 1920 + (x - 96)] = val;
        }
    }

    PointCloud3D cloud;
    const bool cloud_ok = triangulator.reconstruct_point_cloud(left_img.data(), right_img.data(), 1920, 1080, cloud);
    assert(cloud_ok);
    (void)cloud_ok;
    assert(!cloud.vertices.empty());
    std::cout << "       -> Reconstructed " << cloud.vertices.size() << " surface vertices\n";
    std::cout << "       -> PASS\n";
}

void test_rigid_matrix_solver_horn() {
    std::cout << "[TEST] 6-DoF Rigid Matrix Solver (Horn's Quaternion SVD)...\n";

    // 4 Reference non-coplanar points in surgical space (mm)
    std::vector<Point3D> source = {
        Point3D{ 0.0f,  0.0f, 150.0f},
        Point3D{15.0f,  0.0f, 152.0f},
        Point3D{ 0.0f, 20.0f, 149.0f},
        Point3D{15.0f, 20.0f, 155.0f}
    };

    // Apply known 30 degree rotation around Z axis + translation [5.0, -3.0, 12.0]
    float theta = 30.0f * (3.14159265f / 180.0f);
    float cos_t = std::cos(theta);
    float sin_t = std::sin(theta);
    float tx = 5.0f, ty = -3.0f, tz = 12.0f;

    std::vector<Point3D> target;
    for (const auto& p : source) {
        float nx = cos_t * p.x - sin_t * p.y + tx;
        float ny = sin_t * p.x + cos_t * p.y + ty;
        float nz = p.z + tz;
        target.push_back(Point3D{nx, ny, nz});
    }

    RigidMatrixSolver solver;
    RigidTransform xform = solver.solve_rigid_transform(source, target);

    assert(xform.valid);
    std::cout << "       -> Recovered Rigid Transform with Residual RMSE: "
              << xform.residual_rmse_um << " um\n";
    assert(xform.residual_rmse_um < 5.0f); // Residual error < 5 um

    // Verify all transformed source points match targets
    for (size_t i = 0; i < source.size(); ++i) {
        Point3D p_recon = xform.matrix.transform_point(source[i]);
        float err = p_recon.distance_to(target[i]) * 1000.0f; // in um
        assert(err < 5.0f);
    }
    std::cout << "       -> PASS\n";
}

void test_biomechanical_deformation_solver() {
    std::cout << "[TEST] Non-Rigid Biomechanical Tissue Deformation (RBF/TPS)...\n";

    std::vector<Point3D> ref_pts = {
        Point3D{-10.0f, -10.0f, 150.0f},
        Point3D{ 10.0f, -10.0f, 150.0f},
        Point3D{ 10.0f,  10.0f, 150.0f},
        Point3D{-10.0f,  10.0f, 150.0f},
        Point3D{  0.0f,   0.0f, 150.0f} // Center fiducial
    };

    // Deform tissue: center point indented by 0.25 mm (250 um) due to tool contact
    std::vector<Point3D> live_pts = ref_pts;
    live_pts[4].z += 0.25f;
    live_pts[4].x += 0.05f;

    BiomechanicalDeformationSolver solver;
    BiomechanicalParams params;
    params.regularizer_lambda = 0.001f;

    assert(solver.compute_deformation_field(ref_pts, live_pts, params));
    std::cout << "       -> Fitted Deformation Field Residual RMSE: "
              << solver.get_residual_rmse_um() << " um\n";
    assert(solver.get_residual_rmse_um() < 25.0f);

    // Verify center point is accurately warped
    Point3D warped_center = solver.warp_point(ref_pts[4]);
    float err_center = warped_center.distance_to(live_pts[4]) * 1000.0f;
    assert(err_center < 25.0f);
    std::cout << "       -> Warped Center Point Error: " << err_center << " um\n";
    std::cout << "       -> PASS\n";
}

void test_micro_to_macro_coordinate_transformer() {
    std::cout << "[TEST] Microscopic (um) to Macroscopic (mm) Coordinate Transformer...\n";

    CoordinateTransformer transformer;

    // Handpiece docked at [25.0, 30.0, 150.0] mm
    Matrix4x4f docking = Matrix4x4f::translation(25.0f, 30.0f, 150.0f);
    transformer.set_micro_to_macro_rigid(docking);

    // Point in LC-OCT space: X=600 um (0.6 mm), Y=250 um (0.25 mm), Z=100 um (0.1 mm)
    Point3D micro_pt{600.0f, 250.0f, 100.0f};
    Point3D macro_pt = transformer.transform_micro_to_macro(micro_pt);

    std::cout << "       -> Micro [600, 250, 100] um -> Macro ["
              << macro_pt.x << ", " << macro_pt.y << ", " << macro_pt.z << "] mm\n";

    assert(std::abs(macro_pt.x - 25.60f) < 1e-4f);
    assert(std::abs(macro_pt.y - 30.25f) < 1e-4f);
    assert(std::abs(macro_pt.z - 150.10f) < 1e-4f);

    // Round-trip invertibility (nanometer precision < 0.05 um)
    Point3D roundtrip = transformer.transform_macro_to_micro(macro_pt);
    assert(roundtrip.distance_to(micro_pt) < 0.05f);
    std::cout << "       -> PASS\n";
}

void test_closed_loop_120hz_and_safety_interlock() {
    std::cout << "[TEST] 120 Hz Live Tracking, Margin Mapping & Safety Interlock...\n";

    auto engine = RegistrationFactory::create_engine();

    // Register handpiece docking pose
    engine->register_oct_volume(Matrix4x4f::translation(20.0f, 20.0f, 150.0f));

    // Simulate 120 Hz stream of normal stereo tracking frames
    StereoFrameView frame;
    for (uint64_t i = 1; i <= 60; ++i) {
        frame.frame_index = i;
        frame.timestamp_ns = i * 8333333ULL; // 8.33 ms = 120 Hz
        frame.pose_x_mm = 0.005f * std::sin(static_cast<float>(i) * 0.1f);
        frame.pose_y_mm = 0.005f * std::cos(static_cast<float>(i) * 0.1f);
        frame.pose_z_mm = 0.002f;

        const bool track_ok = engine->update_tracking_frame(frame);
        assert(track_ok);
        (void)track_ok;
    }

    auto telem = engine->get_telemetry();
    std::cout << "       -> Tracking Latency: " << telem.tracking_latency_us << " us, "
              << "Tracking Error: " << telem.tracking_error_um << " um\n";
    assert(telem.tracking_error_um < 100.0f);
    assert(!engine->is_motion_interlock_tripped());

    // Map Phase 5 MarginMesh to Galvo targets
    SurgicalCore::AI::MarginMesh mesh;
    SurgicalCore::AI::MarginVertex v1;
    v1.pos = SurgicalCore::AI::Vec3f{500.0f, 500.0f, 200.0f};
    v1.tumor_probability = 0.95f;
    mesh.vertices.push_back(v1);

    std::vector<Point3D> galvo_targets;
    const bool mapped_ok = engine->transform_margin_mesh(mesh, galvo_targets);
    assert(mapped_ok);
    (void)mapped_ok;
    assert(galvo_targets.size() == 1);
    std::cout << "       -> Mapped Margin to Galvo Target: ["
              << galvo_targets[0].x << ", " << galvo_targets[0].y << ", " << galvo_targets[0].z << "] mm\n";

    // Inject sudden motion displacement > 0.10 mm (150 um patient movement)
    frame.frame_index = 61;
    frame.timestamp_ns += 8333333ULL;
    frame.pose_x_mm += 0.150f; // 150 um jerk
    const bool trip_frame_ok = engine->update_tracking_frame(frame);
    assert(trip_frame_ok);
    (void)trip_frame_ok;

    // Interlock MUST trip
    assert(engine->is_motion_interlock_tripped());
    std::cout << "       -> Motion Trip Triggered Successfully upon 150 um displacement!\n";

    // Reset interlock
    engine->reset_motion_interlock();
    assert(!engine->is_motion_interlock_tripped());
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "========================================================\n"
              << " Running SurgicalCore Phase 7 Registration Unit Tests\n"
              << "========================================================\n";

    test_stereo_triangulation();
    test_rigid_matrix_solver_horn();
    test_biomechanical_deformation_solver();
    test_micro_to_macro_coordinate_transformer();
    test_closed_loop_120hz_and_safety_interlock();

    std::cout << "========================================================\n"
              << " All Phase 7 Registration Tests PASSED Successfully!\n"
              << "========================================================\n";
    return 0;
}
