#include "closed_loop_controller.hpp"
#include "fpga_bus_interface.hpp"

#include <sstream>
#include <iomanip>
#include <iostream>
#include <chrono>

namespace SurgicalCore::Ablation {

ClosedLoopSurgicalController::ClosedLoopSurgicalController(
    std::shared_ptr<IGalvoTrajectoryPlanner> planner,
    std::shared_ptr<IFemtosecondAblationSimulator> simulator,
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus)
    : planner_(planner ? planner : std::make_shared<GalvoTrajectoryPlanner>()),
      simulator_(simulator ? simulator : std::make_shared<FemtosecondAblationSimulator>()),
      fpga_bus_(fpga_bus),
      ai_engine_(SurgicalCore::AI::AIFactory::create_engine()),
      registration_engine_(SurgicalCore::Registration::RegistrationFactory::create_engine()) {}

ClosedLoopVerification ClosedLoopSurgicalController::execute_resection_stage(
    SurgicalCore::Reconstruction::SVOVolume& volume,
    uint32_t stage_index) {
    ClosedLoopVerification result;
    result.stage_index = stage_index;

    // ==========================================
    // 1. SENSE & CLASSIFY (Pre-Ablation Pass)
    // ==========================================
    SurgicalCore::AI::VoxelProbabilityMap prob_map;
    if (!ai_engine_->segment_volume(volume, prob_map)) {
        result.is_negative_margin = false;
        return result;
    }

    auto telem_pre = ai_engine_->get_telemetry();
    result.initial_tumor_voxels = telem_pre.tumor_voxels_detected;

    if (result.initial_tumor_voxels == 0) {
        // Already 100% negative margins
        result.remaining_tumor_voxels = 0;
        result.vaporized_tumor_voxels = 0;
        result.margin_clearance_percentage = 100.0f;
        result.is_negative_margin = true;
        result.cryptographic_signoff_hash = "STAGE_CLEARED_000000000000000000000000";
        return result;
    }

    // Extract 3D Margin Iso-Surface Mesh & Depth Profile
    SurgicalCore::AI::MarginMesh margin_mesh;
    ai_engine_->extract_margin_mesh(prob_map, margin_mesh);

    SurgicalCore::AI::DepthProfile depth_profile;
    ai_engine_->calculate_depth_profile(prob_map, depth_profile);
    result.deepest_residual_margin_um = depth_profile.max_invasion_depth_um;

    // ==========================================
    // 2. ACT (Laser Trajectory Planning & Vaporization)
    // ==========================================
    // Map microscopic margin vertices to macroscopic galvo target coordinates (mm)
    std::vector<Point3D> galvo_targets_mm;
    registration_engine_->transform_margin_mesh(margin_mesh, galvo_targets_mm);

    LaserParams laser;
    laser.pulse_energy_uj = 2.5f; // Active ablation fluence
    laser.repetition_rate_khz = 200.0f;

    std::vector<GalvoTrajectoryPoint> trajectory;
    planner_->plan_trajectory(galvo_targets_mm, laser, trajectory);

    // Hardware FPGA Galvo Queue Dispatch
    if (fpga_bus_) {
        const uint64_t now_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        fpga_bus_->feed_watchdog(now_ns);

        std::vector<SurgicalCore::HAL::GalvoCommand> hw_cmds;
        hw_cmds.reserve(trajectory.size());
        for (const auto& pt : trajectory) {
            SurgicalCore::HAL::GalvoCommand cmd;
            cmd.x_um = pt.target_mm.x * 1000.0f;
            cmd.y_um = pt.target_mm.y * 1000.0f;
            cmd.z_um = pt.target_mm.z * 1000.0f;
            cmd.energy_uj = laser.pulse_energy_uj;
            cmd.dwell_time_us = 50; // 20 kHz period = 50 us
            cmd.is_positive_margin = pt.laser_gate_open;
            hw_cmds.push_back(cmd);
        }
        fpga_bus_->submit_galvo_burst(hw_cmds);
    }

    AblationCrater crater;
    simulator_->execute_ablation(trajectory, laser, volume, crater);
    result.vaporized_tumor_voxels = crater.vaporized_voxels_count;

    if (fpga_bus_) {
        auto hw_telem = fpga_bus_->get_crater_telemetry();
        if (hw_telem.vaporized_voxels > 0) {
            result.vaporized_tumor_voxels = std::max(result.vaporized_tumor_voxels, 
                                                    static_cast<uint64_t>(hw_telem.vaporized_voxels));
        }
    }

    // ==========================================
    // 3. VERIFY (Post-Ablation Crater Rescan Pass)
    // ==========================================
    SurgicalCore::AI::VoxelProbabilityMap post_prob_map;
    ai_engine_->segment_volume(volume, post_prob_map);

    auto telem_post = ai_engine_->get_telemetry();
    result.remaining_tumor_voxels = telem_post.tumor_voxels_detected;

    if (result.initial_tumor_voxels > 0) {
        float cleared = static_cast<float>(result.initial_tumor_voxels - result.remaining_tumor_voxels);
        result.margin_clearance_percentage = std::clamp(
            (cleared / static_cast<float>(result.initial_tumor_voxels)) * 100.0f, 0.0f, 100.0f);
    } else {
        result.margin_clearance_percentage = 100.0f;
    }

    result.is_negative_margin = (result.remaining_tumor_voxels == 0);

    // Cryptographic audit signoff hash simulation
    std::stringstream ss;
    ss << "RESECTION-STAGE-" << stage_index << "-CLEAR-"
       << std::hex << (result.initial_tumor_voxels * 31337ULL ^ result.vaporized_tumor_voxels);
    result.cryptographic_signoff_hash = ss.str();

    return result;
}

} // namespace SurgicalCore::Ablation
