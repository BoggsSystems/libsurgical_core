#include "ablation_types.hpp"
#include "ablation_interface.hpp"
#include "ablation_factory.hpp"
#include "f_theta_compensator.hpp"
#include "galvo_trajectory_planner.hpp"
#include "femtosecond_ablation_simulator.hpp"
#include "closed_loop_controller.hpp"

// Upstream components
#include "svo_volume.hpp"
#include "tissue_composer.hpp"

#include <iostream>
#include <cassert>
#include <cmath>
#include <vector>

using namespace SurgicalCore::Ablation;
using SurgicalCore::Reconstruction::SVOVolume;
using SurgicalCore::Simulation::PhantomRecipe;
using SurgicalCore::Simulation::TumorType;
using SurgicalCore::Simulation::TissueComposer;
using SurgicalCore::Simulation::TissueVolume;

void test_f_theta_distortion_and_xy2_100_mapping() {
    std::cout << "[TEST] F-Theta Lens Distortion & XY2-100 16-bit DAC Mapping...\n";

    FThetaDistortionParams params;
    params.focal_length_mm = 50.0f;
    params.field_size_mm = 10.0f;
    params.k1 = -0.00030f; // Barrel distortion
    params.k2 = 0.000002f; // Higher-order term

    FThetaCompensator compensator(params);

    // 1. Center Point Test (0, 0)
    int16_t gx_c = 0, gy_c = 0;
    assert(compensator.forward_compensate(0.0f, 0.0f, gx_c, gy_c));
    assert(gx_c == 0 && gy_c == 0);

    // 2. Corner of Scan Field: (3.5 mm, 3.5 mm)
    float orig_x = 3.5f, orig_y = 3.5f;
    int16_t gx = 0, gy = 0;
    assert(compensator.forward_compensate(orig_x, orig_y, gx, gy));

    std::cout << "       -> Physical (" << orig_x << ", " << orig_y << ") mm -> XY2-100 Counts: ["
              << gx << ", " << gy << "]\n";
    assert(gx > 20000 && gx < 32767);
    assert(gy > 20000 && gy < 32767);

    // 3. Inverse Distortion Recovery Test
    float recon_x = 0.0f, recon_y = 0.0f;
    assert(compensator.inverse_compensate(gx, gy, recon_x, recon_y));

    float err_x_um = std::abs(recon_x - orig_x) * 1000.0f;
    float err_y_um = std::abs(recon_y - orig_y) * 1000.0f;
    std::cout << "       -> Inversion Distortion Error: X=" << err_x_um
              << " um, Y=" << err_y_um << " um\n";

    assert(err_x_um < 1.0f); // Sub-micron geometric distortion precision
    assert(err_y_um < 1.0f);
    std::cout << "       -> PASS\n";
}

void test_20khz_galvo_trajectory_interpolator() {
    std::cout << "[TEST] 20 kHz FPGA Galvo Trajectory Interpolator & Jerk-Limiting...\n";

    auto planner = AblationFactory::create_trajectory_planner();

    // 4 Target margin vertices on a 2 mm tumor perimeter
    std::vector<Point3D> targets = {
        Point3D{0.5f, 0.5f, 0.2f},
        Point3D{1.5f, 0.5f, 0.2f},
        Point3D{1.5f, 1.5f, 0.2f},
        Point3D{0.5f, 1.5f, 0.2f}
    };

    LaserParams laser;
    laser.repetition_rate_khz = 200.0f;

    std::vector<GalvoTrajectoryPoint> trajectory;
    assert(planner->plan_trajectory(targets, laser, trajectory));
    assert(!trajectory.empty());

    // Verify 20 kHz clock spacing (exact 50,000 ns = 50 us steps)
    for (size_t i = 1; i < trajectory.size(); ++i) {
        uint64_t dt_ns = trajectory[i].timestamp_ns - trajectory[i - 1].timestamp_ns;
        assert(dt_ns == 50000ULL);
        assert(trajectory[i].laser_gate_open);
    }

    auto telem = planner->get_telemetry();
    std::cout << "       -> Generated " << telem.trajectory_points_count << " trajectory points ("
              << telem.total_duration_ms << " ms)\n";
    std::cout << "       -> Peak Velocity: " << telem.peak_velocity_mms
              << " mm/s, Peak Accel: " << telem.peak_acceleration_mms2 << " mm/s^2\n";
    std::cout << "       -> Total Pulses Delivered: " << telem.pulses_delivered << "\n";

    // Kinematic constraints verification
    assert(telem.peak_velocity_mms <= 1500.0f);
    assert(telem.peak_acceleration_mms2 <= 40000.0f);
    std::cout << "       -> PASS\n";
}

void test_cold_femtosecond_photodisruption_physics() {
    std::cout << "[TEST] Cold Femtosecond Photodisruption Physics & Non-Thermal Plasma...\n";

    LaserParams active_laser;
    active_laser.pulse_energy_uj = 2.5f;
    active_laser.spot_radius_um = 10.0f;
    active_laser.threshold_fluence_j_cm2 = 1.0f;

    float r_active = FemtosecondAblationSimulator::compute_ablation_radius_um(active_laser);
    std::cout << "       -> Active Laser (2.5 uJ): Ablation Spot Radius = " << r_active << " um\n";
    assert(r_active >= 5.0f && r_active <= 20.0f);

    // Sub-threshold laser energy test
    LaserParams sub_laser = active_laser;
    sub_laser.pulse_energy_uj = 0.5f; // Sub-threshold
    float r_sub = FemtosecondAblationSimulator::compute_ablation_radius_um(sub_laser);
    assert(r_sub == 0.0f); // No tissue breakdown occurs below threshold

    // Volumetric crater vaporization test
    SVOVolume volume(64, 64, 48, {1.2f, 1.2f, 1.2f});
    // Populate tissue block with 55 dB reflectivity
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 48; ++z) {
                volume.set_voxel(x, y, z, 55.0f);
            }
        }
    }

    auto sim = AblationFactory::create_ablation_simulator();

    // Create single ablation spot trajectory at center (voxel 32, 32 -> 0.0384 mm)
    std::vector<GalvoTrajectoryPoint> spot_traj;
    GalvoTrajectoryPoint pt;
    pt.target_mm = Point3D{0.0384f, 0.0384f, 0.020f};
    pt.laser_gate_open = true;
    spot_traj.push_back(pt);

    AblationCrater crater;
    assert(sim->execute_ablation(spot_traj, active_laser, volume, crater));

    std::cout << "       -> Vaporized " << crater.vaporized_voxels_count
              << " voxels into clean crater (Evacuated: "
              << crater.evacuated_volume_mm3 * 1e6f << " nl)\n";
    assert(crater.vaporized_voxels_count > 0);

    // Verify center voxel was converted to air (20.0 dB)
    float center_db = volume.get_voxel(32, 32, 16);
    assert(center_db == 20.0f);
    std::cout << "       -> Center Voxel Reflectivity: " << center_db << " dB (Air)\n";
    std::cout << "       -> PASS\n";
}

void test_closed_loop_sense_classify_act_verify() {
    std::cout << "[TEST] Closed-Loop Sense -> Classify -> Act -> Verify Resection Cycle...\n";

    // 1. Generate Synthetic Tumor Phantom
    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 48;
    recipe.tumor_type = TumorType::SOLID_NODULAR;
    recipe.tumor_center_um = {38.0f, 38.0f, 25.0f};
    recipe.tumor_radius_um = 12.0f;

    TissueComposer composer;
    TissueVolume sim_vol = composer.generate_phantom(recipe);

    SVOVolume svo(64, 64, 48, {1.2f, 1.2f, 1.2f});
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 48; ++z) {
                const auto s = sim_vol.get_sample(x, y, z);
                float db = s.backscatter_efficiency * 500.0f + 25.0f;
                svo.set_voxel(x, y, z, db);
            }
        }
    }

    auto controller = AblationFactory::create_closed_loop_controller();

    // Execute Autonomous Closed-Loop Surgical Resection Stage
    ClosedLoopVerification stage_report = controller->execute_resection_stage(svo, 1);

    std::cout << "       -> Initial Tumor Voxels Detected: " << stage_report.initial_tumor_voxels << "\n";
    std::cout << "       -> Vaporized Tumor Voxels:        " << stage_report.vaporized_tumor_voxels << "\n";
    std::cout << "       -> Remaining Tumor Voxels:        " << stage_report.remaining_tumor_voxels << "\n";
    std::cout << "       -> Margin Clearance:              " << stage_report.margin_clearance_percentage << "%\n";
    std::cout << "       -> Cryptographic Sign-Off Hash:   " << stage_report.cryptographic_signoff_hash << "\n";

    assert(stage_report.initial_tumor_voxels > 0);
    assert(stage_report.vaporized_tumor_voxels > 0);
    assert(stage_report.margin_clearance_percentage > 90.0f);
    assert(!stage_report.cryptographic_signoff_hash.empty());

    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "========================================================\n"
              << " Running SurgicalCore Phase 8 Ablation Unit Tests\n"
              << "========================================================\n";

    test_f_theta_distortion_and_xy2_100_mapping();
    test_20khz_galvo_trajectory_interpolator();
    test_cold_femtosecond_photodisruption_physics();
    test_closed_loop_sense_classify_act_verify();

    std::cout << "========================================================\n"
              << " All Phase 8 Ablation Tests PASSED Successfully!\n"
              << "========================================================\n";
    return 0;
}
