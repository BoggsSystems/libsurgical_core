#include "galvo_trajectory_planner.hpp"

#include <cmath>
#include <algorithm>

namespace SurgicalCore::Ablation {

GalvoTrajectoryPlanner::GalvoTrajectoryPlanner(std::shared_ptr<IFThetaCompensator> compensator)
    : compensator_(compensator ? compensator : std::make_shared<FThetaCompensator>()) {}

bool GalvoTrajectoryPlanner::plan_trajectory(
    const std::vector<Point3D>& targets_mm,
    const LaserParams& laser,
    std::vector<GalvoTrajectoryPoint>& out_trajectory) {
    out_trajectory.clear();
    if (targets_mm.empty()) {
        return false;
    }

    telemetry_ = AblationTelemetry{};
    uint64_t current_time_ns = 0;
    const uint64_t dt_ns = 50000ULL; // 50 microseconds = 20 kHz
    const float scan_velocity = std::min(max_velocity_mms_, 800.0f); // 800 mm/s scanning

    // Start at first target
    Point3D current_pos = targets_mm.front();

    for (size_t seg = 0; seg < targets_mm.size(); ++seg) {
        Point3D target = targets_mm[seg];
        float dist = current_pos.distance_to(target);

        // If distance is very small (dwell on same spot)
        if (dist < 0.005f) {
            GalvoTrajectoryPoint pt;
            pt.timestamp_ns = current_time_ns;
            pt.target_mm = target;
            pt.velocity_mms = 0.0f;
            pt.acceleration_mms2 = 0.0f;
            pt.laser_gate_open = true;
            pt.is_transition_move = false;

            compensator_->forward_compensate(target.x, target.y, pt.galvo_x_counts, pt.galvo_y_counts);
            out_trajectory.push_back(pt);

            current_time_ns += dt_ns;
            continue;
        }

        // Segment duration
        float seg_duration_sec = dist / scan_velocity;
        uint32_t steps = std::max(1U, static_cast<uint32_t>(std::round(seg_duration_sec / dt_sec_)));

        Point3D prev_step_pos = current_pos;
        float prev_vel = 0.0f;

        for (uint32_t s = 1; s <= steps; ++s) {
            float alpha = static_cast<float>(s) / static_cast<float>(steps);

            // S-curve smooth-step interpolation: alpha_s = 3*alpha^2 - 2*alpha^3
            float alpha_s = alpha * alpha * (3.0f - 2.0f * alpha);
            Point3D step_pos = current_pos + (target - current_pos) * alpha_s;

            float step_dist = prev_step_pos.distance_to(step_pos);
            float vel = step_dist / dt_sec_;
            float accel = std::clamp((vel - prev_vel) / dt_sec_, -max_accel_mms2_, max_accel_mms2_);

            GalvoTrajectoryPoint pt;
            pt.timestamp_ns = current_time_ns;
            pt.target_mm = step_pos;
            pt.velocity_mms = vel;
            pt.acceleration_mms2 = accel;
            pt.laser_gate_open = true;
            pt.is_transition_move = false;

            compensator_->forward_compensate(step_pos.x, step_pos.y, pt.galvo_x_counts, pt.galvo_y_counts);
            out_trajectory.push_back(pt);

            telemetry_.peak_velocity_mms = std::max(telemetry_.peak_velocity_mms, vel);
            telemetry_.peak_acceleration_mms2 = std::max(telemetry_.peak_acceleration_mms2, std::abs(accel));

            prev_step_pos = step_pos;
            prev_vel = vel;
            current_time_ns += dt_ns;
        }

        current_pos = target;
    }

    // Telemetry updates
    telemetry_.trajectory_points_count = static_cast<uint32_t>(out_trajectory.size());
    telemetry_.total_duration_ms = static_cast<float>(current_time_ns) * 1e-6f;
    // Number of laser pulses = duration * repetition rate
    telemetry_.pulses_delivered = static_cast<uint64_t>(
        (telemetry_.total_duration_ms * 0.001f) * (laser.repetition_rate_khz * 1000.0f));

    return !out_trajectory.empty();
}

bool GalvoTrajectoryPlanner::plan_pattern_trajectory(
    AblationPattern pattern,
    const std::vector<Point3D>& targets_mm,
    const LaserParams& laser,
    std::vector<GalvoTrajectoryPoint>& out_trajectory) {
    if (targets_mm.empty()) return false;

    // Calculate centroid
    Point3D centroid{0.0f, 0.0f, 0.0f};
    for (const auto& pt : targets_mm) {
        centroid = centroid + pt;
    }
    centroid = centroid * (1.0f / targets_mm.size());

    std::vector<Point3D> pattern_targets;

    if (pattern == AblationPattern::SPIRAL_ARCHIMEDEAN) {
        // Find maximum radius
        float max_r = 0.1f;
        for (const auto& pt : targets_mm) {
            max_r = std::max(max_r, std::sqrt((pt.x - centroid.x)*(pt.x - centroid.x) + 
                                              (pt.y - centroid.y)*(pt.y - centroid.y)));
        }
        max_r = std::min(max_r, 4.0f); // Max 4mm radius for safety

        // Pitch = spot diameter (20 um = 0.02 mm)
        const float pitch_mm = std::max(0.015f, laser.spot_radius_um * 2e-3f);
        const float b = pitch_mm / (2.0f * 3.14159265f);
        const float theta_max = max_r / b;
        const float d_theta = 0.2f; // angular step

        for (float theta = 0.0f; theta <= theta_max; theta += d_theta) {
            float r = b * theta;
            Point3D sp;
            sp.x = centroid.x + r * std::cos(theta);
            sp.y = centroid.y + r * std::sin(theta);
            sp.z = centroid.z;
            pattern_targets.push_back(sp);
        }
    } else if (pattern == AblationPattern::BIDIRECTIONAL_RASTER) {
        // Bounding box raster
        float min_x = centroid.x, max_x = centroid.x;
        float min_y = centroid.y, max_y = centroid.y;
        for (const auto& pt : targets_mm) {
            min_x = std::min(min_x, pt.x); max_x = std::max(max_x, pt.x);
            min_y = std::min(min_y, pt.y); max_y = std::max(max_y, pt.y);
        }
        const float step_y = std::max(0.015f, laser.spot_radius_um * 2e-3f);
        bool forward = true;
        for (float y = min_y; y <= max_y; y += step_y) {
            if (forward) {
                pattern_targets.push_back(Point3D{min_x, y, centroid.z});
                pattern_targets.push_back(Point3D{max_x, y, centroid.z});
            } else {
                pattern_targets.push_back(Point3D{max_x, y, centroid.z});
                pattern_targets.push_back(Point3D{min_x, y, centroid.z});
            }
            forward = !forward;
        }
    } else { // PERIMETER_CONTOUR
        // Sort points angularly around centroid to form contour
        pattern_targets = targets_mm;
        std::sort(pattern_targets.begin(), pattern_targets.end(),
            [&centroid](const Point3D& a, const Point3D& b) {
                return std::atan2(a.y - centroid.y, a.x - centroid.x) <
                       std::atan2(b.y - centroid.y, b.x - centroid.x);
            });
        // Close the contour loop
        if (!pattern_targets.empty()) {
            pattern_targets.push_back(pattern_targets.front());
        }
    }

    return plan_trajectory(pattern_targets, laser, out_trajectory);
}

AblationTelemetry GalvoTrajectoryPlanner::get_telemetry() const noexcept {
    return telemetry_;
}

} // namespace SurgicalCore::Ablation
