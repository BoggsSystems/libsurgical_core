#include "spatial_registration_engine.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Registration {

SpatialRegistrationEngine::SpatialRegistrationEngine()
    : last_frame_time_(std::chrono::high_resolution_clock::now()) {
    // Default reference fiducials on surgical wound bed perimeter
    set_reference_fiducials({
        Point3D{-10.0f, -10.0f, 150.0f},
        Point3D{ 10.0f, -10.0f, 150.0f},
        Point3D{ 10.0f,  10.0f, 150.0f},
        Point3D{-10.0f,  10.0f, 150.0f}
    });

    detected_3d_scratch_.reserve(16);
    telemetry_.tracking_rate_hz = 120.0f;
    telemetry_.tracking_error_um = 0.0f;
}

void SpatialRegistrationEngine::set_reference_fiducials(const std::vector<Point3D>& fiducials_mm) {
    reference_fiducials_ = fiducials_mm;
    current_fiducials_ = fiducials_mm;
    deform_solver_.compute_deformation_field(reference_fiducials_, current_fiducials_);
}

bool SpatialRegistrationEngine::register_oct_volume(const Matrix4x4f& handpiece_docking_pose) {
    coord_transformer_.set_micro_to_macro_rigid(handpiece_docking_pose);
    is_initialized_ = true;
    return true;
}

bool SpatialRegistrationEngine::update_tracking_frame(const SurgicalCore::HAL::StereoFrameView& frame) {
    auto start_time = std::chrono::high_resolution_clock::now();

    bool processed_from_images = false;

    if (frame.left_image != nullptr && frame.right_image != nullptr && frame.width > 0 && frame.height > 0) {
        auto left_markers = marker_detector_.detect_circular_markers(frame.left_image, frame.width, frame.height);
        auto right_markers = marker_detector_.detect_circular_markers(frame.right_image, frame.width, frame.height);
        auto matches = marker_detector_.match_stereo_markers(left_markers, right_markers);

        if (matches.size() >= 3) {
            detected_3d_scratch_.clear();
            for (const auto& match : matches) {
                Point3D pt = triangulator_.triangulate_point(
                    match.first.center.u, match.first.center.v,
                    match.second.center.u, match.second.center.v);
                detected_3d_scratch_.push_back(pt);
            }
            const auto& detected_3d = detected_3d_scratch_;

            if (!is_initialized_ || reference_fiducials_.empty()) {
                reference_fiducials_ = detected_3d;
                current_fiducials_ = detected_3d;
                last_tracking_pose_ = Point3D{0.0f, 0.0f, 0.0f};
                is_initialized_ = true;
            }

            Point3D centroid_ref{0.0f, 0.0f, 0.0f};
            Point3D centroid_det{0.0f, 0.0f, 0.0f};
            for (const auto& pt : detected_3d) {
                centroid_det = centroid_det + pt;
            }
            centroid_det = centroid_det / static_cast<float>(detected_3d.size());

            for (const auto& pt : reference_fiducials_) {
                centroid_ref = centroid_ref + pt;
            }
            centroid_ref = centroid_ref / static_cast<float>(reference_fiducials_.size());

            Point3D current_pose = centroid_det - centroid_ref;
            float displacement = current_pose.distance_to(last_tracking_pose_);
            telemetry_.current_motion_displacement_mm = displacement;

            if (displacement > 0.10f || frame.motion_trip_detected) {
                motion_trip_interlock_ = true;
                telemetry_.motion_trip_interlock = true;
            }

            last_tracking_pose_ = current_pose;
            current_fiducials_ = detected_3d;

            RigidTransform rigid = rigid_solver_.solve_rigid_transform(reference_fiducials_, current_fiducials_);
            live_rigid_tracking_transform_ = rigid.matrix;
            telemetry_.rigid_rmse_um = rigid.residual_rmse_um;

            deform_solver_.compute_deformation_field(reference_fiducials_, current_fiducials_);
            telemetry_.nonrigid_rmse_um = deform_solver_.get_residual_rmse_um();
            telemetry_.tracking_error_um = telemetry_.nonrigid_rmse_um;

            processed_from_images = true;
        }
    }

    if (!processed_from_images) {
        Point3D current_pose{frame.pose_x_mm, frame.pose_y_mm, frame.pose_z_mm};

        if (!is_initialized_) {
            last_tracking_pose_ = current_pose;
            is_initialized_ = true;
        }

        // 1. Evaluate Motion Displacement Magnitude
        float displacement = current_pose.distance_to(last_tracking_pose_);
        telemetry_.current_motion_displacement_mm = displacement;

        // Safety Interlock Trip: cut laser if displacement > 0.10 mm (100 um)
        if (displacement > 0.10f || frame.motion_trip_detected) {
            motion_trip_interlock_ = true;
            telemetry_.motion_trip_interlock = true;
        }

        last_tracking_pose_ = current_pose;

        // 2. Update Live Fiducial Constellation (synthetic respiration strictly gated behind simulation toggle)
        float resp_disp_z = 0.0f;
        if (synthetic_respiration_enabled_) {
            const float time_sec = static_cast<float>(frame.timestamp_ns) * 1e-9f;
            const float resp_phase = 2.0f * 3.14159265f * 0.20f * time_sec; // 0.20 Hz simulation wave
            resp_disp_z = 0.040f * std::sin(resp_phase);                    // 40 um excursion
        }

        for (size_t i = 0; i < reference_fiducials_.size(); ++i) {
            current_fiducials_[i] = reference_fiducials_[i] + current_pose;
            current_fiducials_[i].z += resp_disp_z;
        }

        // 3. Solve Rigid Alignment
        RigidTransform rigid = rigid_solver_.solve_rigid_transform(reference_fiducials_, current_fiducials_);
        live_rigid_tracking_transform_ = rigid.matrix;
        telemetry_.rigid_rmse_um = rigid.residual_rmse_um;

        // 4. Solve Non-Rigid Biomechanical Tissue Deformation
        deform_solver_.compute_deformation_field(reference_fiducials_, current_fiducials_);
        telemetry_.nonrigid_rmse_um = deform_solver_.get_residual_rmse_um();

        // 5. True Measured Tracking Residual Error (no synthetic offset)
        telemetry_.tracking_error_um = telemetry_.nonrigid_rmse_um;
    }

    // 6. Update Telemetry
    auto end_time = std::chrono::high_resolution_clock::now();
    float latency_us = std::chrono::duration<float, std::micro>(end_time - start_time).count();
    telemetry_.tracking_latency_us = latency_us;
    telemetry_.total_frames_tracked++;

    float frame_dt_s = std::chrono::duration<float>(end_time - last_frame_time_).count();
    if (frame_dt_s > 0.0f) {
        telemetry_.tracking_rate_hz = 0.9f * telemetry_.tracking_rate_hz + 0.1f * (1.0f / frame_dt_s);
    }
    last_frame_time_ = end_time;

    return true;
}

Point3D SpatialRegistrationEngine::map_margin_point_to_galvo(const Point3D& margin_pt_um) const {
    // 1. Transform from microscopic LC-OCT space (um) to macroscopic nominal surgical space (mm)
    Point3D nominal_macro_mm = coord_transformer_.transform_micro_to_macro(margin_pt_um);

    // 2. Warp through live biomechanical deformation field
    return deform_solver_.warp_point(nominal_macro_mm);
}

bool SpatialRegistrationEngine::transform_margin_mesh(
    const SurgicalCore::AI::MarginMesh& in_mesh,
    std::vector<Point3D>& out_galvo_targets_mm) {
    out_galvo_targets_mm.clear();
    out_galvo_targets_mm.reserve(in_mesh.vertices.size());

    for (const auto& v : in_mesh.vertices) {
        Point3D pt_um{v.pos.x, v.pos.y, v.pos.z};
        out_galvo_targets_mm.push_back(map_margin_point_to_galvo(pt_um));
    }

    return !out_galvo_targets_mm.empty();
}

RegistrationTelemetry SpatialRegistrationEngine::get_telemetry() const noexcept {
    return telemetry_;
}

bool SpatialRegistrationEngine::is_motion_interlock_tripped() const noexcept {
    return motion_trip_interlock_;
}

void SpatialRegistrationEngine::reset_motion_interlock() {
    motion_trip_interlock_ = false;
    telemetry_.motion_trip_interlock = false;
}

HandEyeCalibrationResult SpatialRegistrationEngine::calibrate_hand_eye(
    const std::vector<Matrix4x4f>& camera_motions,
    const std::vector<Matrix4x4f>& laser_motions) {
    auto res = hand_eye_calibrator_.solve_hand_eye(camera_motions, laser_motions);
    if (res.converged) {
        coord_transformer_.set_micro_to_macro_rigid(res.X);
        world_to_actuator_transform_ = res.X.inverse_rigid();
    }
    return res;
}

Point3D SpatialRegistrationEngine::transform_sensor_to_actuator_se3(
    const Point3D& sensor_pt_mm,
    const Matrix4x4f& T_sensor_to_world,
    Point3D* out_world_pt_mm) const noexcept
{
    const Point3D p_world = T_sensor_to_world.transform_point(sensor_pt_mm);
    if (out_world_pt_mm != nullptr) {
        *out_world_pt_mm = p_world;
    }
    return world_to_actuator_transform_.transform_point(p_world);
}

} // namespace SurgicalCore::Registration
