#include "closed_loop_controller.hpp"
#include "fpga_bus_interface.hpp"
#include "galvo_frame_packer.hpp"

#include <sstream>
#include <iomanip>
#include <iostream>
#include <chrono>
#include <numeric>
#include <algorithm>

namespace SurgicalCore::Ablation {

ClosedLoopSurgicalController::ClosedLoopSurgicalController(
    std::shared_ptr<IGalvoTrajectoryPlanner> planner,
    std::shared_ptr<IFemtosecondAblationSimulator> simulator,
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus)
    : planner_(planner ? planner : std::make_shared<GalvoTrajectoryPlanner>()),
      simulator_(simulator ? simulator : std::make_shared<FemtosecondAblationSimulator>()),
      fpga_bus_(fpga_bus),
      ai_engine_(SurgicalCore::AI::AIFactory::create_engine()),
      registration_engine_(SurgicalCore::Registration::RegistrationFactory::create_engine()) {
    SurgicalCore::AI::StreamingPipelineConfig stream_cfg{};
    stream_cfg.model_config.backend = SurgicalCore::AI::BackendType::TENSORRT_CUDA;
    stream_cfg.kerf_ribbon_mode = true;
    stream_cfg.kerf_ribbon_stride_y = 4;
    streaming_pipeline_ = std::make_unique<SurgicalCore::AI::StreamingAIPipeline>(stream_cfg);
    streaming_pipeline_->initialize();
}

ClosedLoopVerification ClosedLoopSurgicalController::execute_resection_stage(
    SurgicalCore::Reconstruction::SVOVolume& volume,
    uint32_t stage_index) {
    ClosedLoopVerification result;
    result.stage_index = stage_index;

    // ==========================================
    // 1. SENSE & CLASSIFY (Pre-Ablation Pass)
    // ==========================================
    if (policy_) {
        std::string veto_reason;
        if (policy_->check_pre_ablation_veto(volume, veto_reason)) {
            result.veto_triggered = true;
            result.veto_reason = std::move(veto_reason);
            result.is_negative_margin = false;
            return result;
        }
    }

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

    if (policy_) {
        std::erase_if(galvo_targets_mm, [&](const Point3D& pt) {
            return !policy_->allow_target_point(volume, pt);
        });
    }

    LaserParams laser;
    laser.pulse_energy_uj = 2.5f; // Active ablation fluence
    laser.repetition_rate_khz = 200.0f;
    if (policy_) {
        laser = policy_->configure_laser_params(laser);
    }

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

ClosedLoopVerification ClosedLoopSurgicalController::execute_streaming_closed_loop(
    SurgicalCore::Reconstruction::SVOVolume& volume,
    uint32_t kerf_stride_y) {
    ClosedLoopVerification result{};
    result.stage_index = 1;

    if (policy_) {
        std::string veto_reason;
        if (policy_->check_pre_ablation_veto(volume, veto_reason)) {
            result.veto_triggered = true;
            result.veto_reason = std::move(veto_reason);
            result.is_negative_margin = false;
            return result;
        }
    }

    const uint32_t pw = std::min<uint32_t>(64u, volume.width());
    const uint32_t pd = std::min<uint32_t>(64u, volume.depth());
    const uint32_t py_slices = std::min<uint32_t>(64u, volume.height());
    const uint32_t stride = std::max<uint32_t>(1u, std::min<uint32_t>(kerf_stride_y, py_slices));

    SurgicalCore::AI::StreamingPipelineConfig cfg{};
    cfg.model_config.backend = SurgicalCore::AI::BackendType::TENSORRT_CUDA;
    cfg.model_config.window_size_x = pw;
    cfg.model_config.window_size_y = py_slices;
    cfg.model_config.window_size_z = pd;
    cfg.buffer_capacity_y = std::max<uint32_t>(256u, volume.height() + 16u);
    cfg.patch_width = pw;
    cfg.patch_depth = pd;
    cfg.patch_slices_y = py_slices;
    cfg.kerf_ribbon_mode = true;
    cfg.kerf_ribbon_stride_y = stride;

    SurgicalCore::AI::StreamingAIPipeline pipeline(cfg);
    pipeline.initialize();

    LaserParams laser{};
    laser.pulse_energy_uj = 2.5f;
    laser.repetition_rate_khz = 200.0f;
    if (policy_) {
        laser = policy_->configure_laser_params(laser);
    }
    const uint16_t power_dac = static_cast<uint16_t>(std::clamp(std::lround(laser.pulse_energy_uj), 1L, 65535L));

    std::vector<float> bscan_slice(static_cast<size_t>(pw) * pd, 0.0f);
    SurgicalCore::AI::MarginMesh slab_mesh{};
    SurgicalCore::AI::MarginClearanceReport slab_report{};
    std::vector<Point3D> galvo_targets_mm;
    std::vector<GalvoTrajectoryPoint> slab_trajectory;
    std::vector<GalvoTrajectoryPoint> full_trajectory;
    std::vector<float> slab_latencies_ms;

    uint32_t slab_origin_y = 0;
    for (uint32_t y = 0; y < volume.height(); ++y) {
        const auto t_cycle_start = std::chrono::steady_clock::now();

        // Extract reconstructed B-scan ribbon slice from active volume
        for (uint32_t z = 0; z < pd; ++z) {
            const float* src_row = volume.data() + (static_cast<size_t>(y) * volume.depth() + z) * volume.width();
            std::copy_n(src_row, pw, bscan_slice.data() + static_cast<size_t>(z) * pw);
        }

        const uint64_t ts_ns = static_cast<uint64_t>(y) * 640'000ULL;
        pipeline.push_b_scan(y, bscan_slice.data(), bscan_slice.size(), ts_ns);

        double infer_ms = 0.0;
        double mesh_ms = 0.0;
        while (pipeline.process_next_slab_sync(slab_mesh, slab_report, infer_ms, mesh_ms)) {
            const float y_offset_um = static_cast<float>(slab_origin_y) * volume.pitch_um().y;
            for (auto& v : slab_mesh.vertices) {
                v.pos.y += y_offset_um;
            }

            galvo_targets_mm.clear();
            registration_engine_->transform_margin_mesh(slab_mesh, galvo_targets_mm);

            if (policy_) {
                std::erase_if(galvo_targets_mm, [&](const Point3D& pt) {
                    return !policy_->allow_target_point(volume, pt);
                });
            }

            slab_trajectory.clear();
            if (!galvo_targets_mm.empty()) {
                planner_->plan_trajectory(galvo_targets_mm, laser, slab_trajectory);
            }

            if (fpga_bus_ && !slab_trajectory.empty()) {
                fpga_bus_->feed_watchdog(ts_ns + 1'000ULL);
                for (const auto& pt : slab_trajectory) {
                    const auto packed = SurgicalCore::HAL::GalvoFramePacker::pack_counts(
                        pt.galvo_x_counts, pt.galvo_y_counts, power_dac,
                        pt.laser_gate_open, pt.laser_gate_open);
                    fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_LO, packed.lo());
                    fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_HI, packed.hi());
                    result.bar0_fifo_frames_pushed++;
                }
            }

            full_trajectory.insert(full_trajectory.end(), slab_trajectory.begin(), slab_trajectory.end());

            const auto t_cycle_end = std::chrono::steady_clock::now();
            const float cycle_ms = std::chrono::duration<float, std::milli>(t_cycle_end - t_cycle_start).count();
            slab_latencies_ms.push_back(cycle_ms);
            result.streaming_slabs_processed++;
            slab_origin_y += stride;
        }
    }

    // Count initial tumor voxels before crater update, execute ablation, and verify clearance
    SurgicalCore::AI::VoxelProbabilityMap pre_map;
    ai_engine_->segment_volume(volume, pre_map);
    result.initial_tumor_voxels = ai_engine_->get_telemetry().tumor_voxels_detected;

    if (!full_trajectory.empty()) {
        AblationCrater crater{};
        simulator_->execute_ablation(full_trajectory, laser, volume, crater);
        result.vaporized_tumor_voxels = crater.vaporized_voxels_count;
    }
    if (fpga_bus_) {
        const auto hw_telem = fpga_bus_->get_crater_telemetry();
        result.vaporized_tumor_voxels = std::max<uint64_t>(result.vaporized_tumor_voxels, hw_telem.vaporized_voxels);
    }

    SurgicalCore::AI::VoxelProbabilityMap post_map;
    ai_engine_->segment_volume(volume, post_map);
    result.remaining_tumor_voxels = ai_engine_->get_telemetry().tumor_voxels_detected;

    if (result.initial_tumor_voxels > 0) {
        const float cleared = static_cast<float>(
            result.initial_tumor_voxels > result.remaining_tumor_voxels
                ? (result.initial_tumor_voxels - result.remaining_tumor_voxels)
                : 0ULL);
        result.margin_clearance_percentage =
            std::clamp((cleared / static_cast<float>(result.initial_tumor_voxels)) * 100.0f, 0.0f, 100.0f);
    } else {
        result.margin_clearance_percentage = 100.0f;
    }
    result.is_negative_margin = (result.remaining_tumor_voxels == 0);

    if (!slab_latencies_ms.empty()) {
        std::sort(slab_latencies_ms.begin(), slab_latencies_ms.end());
        result.mean_slab_loop_latency_ms =
            std::accumulate(slab_latencies_ms.begin(), slab_latencies_ms.end(), 0.0f) /
            static_cast<float>(slab_latencies_ms.size());
        const size_t p99_idx = static_cast<size_t>(static_cast<float>(slab_latencies_ms.size()) * 0.99f);
        result.p99_slab_loop_latency_ms =
            slab_latencies_ms[std::min(p99_idx, slab_latencies_ms.size() - 1)];
    }

    std::stringstream ss;
    ss << "STREAMING-LOOP-SLABS-" << result.streaming_slabs_processed << "-FIFO-" << result.bar0_fifo_frames_pushed;
    result.cryptographic_signoff_hash = ss.str();
    return result;
}

} // namespace SurgicalCore::Ablation
