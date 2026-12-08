#include <iostream>
#include <cassert>
#include <vector>
#include <chrono>
#include <memory>
#include <cmath>

#include "fpga_bus_interface.hpp"
#include "virtual_fpga_bus.hpp"
#include "ablation_types.hpp"
#include "ablation_interface.hpp"
#include "ablation_factory.hpp"
#include "f_theta_compensator.hpp"
#include "galvo_trajectory_planner.hpp"
#include "femtosecond_ablation_simulator.hpp"
#include "closed_loop_controller.hpp"
#include "svo_volume.hpp"
#include "tissue_composer.hpp"

#ifdef __linux__
#include "linux_fpga_bus.hpp"
#endif

using namespace SurgicalCore::HAL;
using namespace SurgicalCore::Ablation;
using SurgicalCore::Reconstruction::SVOVolume;
using namespace SurgicalCore::Simulation;

// Helper to obtain active FPGA bus (Linux hardware driver if present, otherwise VirtualFPGABus)
std::shared_ptr<IFPGABus> create_test_fpga_bus() {
#ifdef __linux__
    auto linux_bus = std::make_shared<LinuxFPGABus>("/dev/surgical_fpga0");
    if (linux_bus->is_connected()) {
        std::cout << "  [HAL] Attached to physical Linux kernel driver: /dev/surgical_fpga0\n";
        return linux_bus;
    }
#endif
    return std::make_shared<VirtualFPGABus>();
}

void test_galvo_burst_fifo_integrity() {
    std::cout << "[Test 1] Testing Hardware Galvo FIFO Burst Submission & Integrity...\n";

    auto bus = create_test_fpga_bus();
    assert(bus != nullptr);

    // Ensure bus is armed and cleared
    bus->reset_interlock();

    // Prepare burst of 1,000 XY2-100 commands
    std::vector<GalvoCommand> burst;
    burst.reserve(1000);
    for (int i = 0; i < 1000; ++i) {
        GalvoCommand cmd;
        cmd.x_um = static_cast<float>((i % 50) * 10 - 250);
        cmd.y_um = static_cast<float>((i / 50) * 10 - 250);
        cmd.z_um = 100.0f;
        cmd.energy_uj = 2.5f;
        cmd.dwell_time_us = 50;
        cmd.is_positive_margin = true;
        burst.push_back(cmd);
    }

    bool submitted = bus->submit_galvo_burst(burst);
    assert(submitted && "submit_galvo_burst failed!");

    auto telem = bus->get_crater_telemetry();
    std::cout << "  - Submitted: 1,000 commands\n";
    std::cout << "  - Executed in hardware: " << telem.executed_commands << "\n";
    std::cout << "  - Accumulated crater depth: " << telem.crater_depth_um << " um\n";
    std::cout << "  - Optical energy delivered: " << telem.energy_delivered_uj << " uJ\n";

    assert(telem.executed_commands >= 1000 && "Executed commands must match or exceed burst count!");
    assert(telem.crater_depth_um > 0 && "Hardware crater depth must advance!");

    bus->flush_galvo_queue();
    assert(bus->get_galvo_queue_depth() == 0 && "Galvo queue should be empty after flush!");

    std::cout << "[Test 1 PASSED]\n\n";
}

void test_interlock_safety_rejection() {
    std::cout << "[Test 2] Testing Hardware E-Stop Interlock Command Rejection...\n";

    auto bus = create_test_fpga_bus();
    bus->reset_interlock();

    // Verify initial command submission succeeds
    GalvoCommand cmd;
    cmd.x_um = 0.0f; cmd.y_um = 0.0f; cmd.is_positive_margin = true;
    assert(bus->submit_galvo_command(cmd) && "Initial command should succeed");

    // Trip Emergency Stop loop
    bus->trip_interlock(InterlockCause::E_STOP_BUTTON);
    auto status = bus->get_interlock_status();
    assert(!status.is_cleared && "Interlock must report not cleared");
    assert(status.active_fault == InterlockCause::E_STOP_BUTTON);

    // Attempt submitting burst while tripped - must be rejected
    std::vector<GalvoCommand> burst(10, cmd);
    bool rejected = !bus->submit_galvo_burst(burst);
    std::cout << "  - Interlock tripped: E-Stop Button\n";
    std::cout << "  - Hardware command submission rejected: " << (rejected ? "YES (SAFE)" : "NO (FAIL)") << "\n";
    assert(rejected && "Hardware bus must reject laser commands when interlock is tripped!");

    // Reset interlock
    bus->reset_interlock();
    assert(bus->get_interlock_status().is_cleared && "Interlock must clear after reset");
    assert(bus->submit_galvo_burst(burst) && "Commands must succeed after reset");

    std::cout << "[Test 2 PASSED]\n\n";
}

void test_multi_pattern_trajectory_planning() {
    std::cout << "[Test 3] Testing Spiral, Raster, and Contour Trajectory Patterns...\n";

    auto compensator = std::make_shared<FThetaCompensator>();
    GalvoTrajectoryPlanner planner(compensator);

    LaserParams laser;
    laser.spot_radius_um = 10.0f; // 20 um spot diameter
    laser.pulse_energy_uj = 2.5f;
    laser.repetition_rate_khz = 200.0f;

    // Create a circular cluster of margin points (solid nodular lesion radius 1.2 mm)
    std::vector<Point3D> targets;
    for (int deg = 0; deg < 360; deg += 15) {
        float rad = static_cast<float>(deg) * 3.14159265f / 180.0f;
        targets.push_back(Point3D{1.2f * std::cos(rad), 1.2f * std::sin(rad), 0.5f});
    }

    // 1. Archimedean Spiral Pattern
    std::vector<GalvoTrajectoryPoint> spiral_traj;
    bool spiral_ok = planner.plan_pattern_trajectory(
        AblationPattern::SPIRAL_ARCHIMEDEAN, targets, laser, spiral_traj);
    assert(spiral_ok && !spiral_traj.empty());
    std::cout << "  - Spiral Pattern: " << spiral_traj.size() << " trajectory points generated\n";

    // Verify XY2-100 DAC counts and jerk bounds
    for (const auto& pt : spiral_traj) {
        assert(pt.galvo_x_counts >= -32768 && pt.galvo_x_counts <= 32767);
        assert(pt.galvo_y_counts >= -32768 && pt.galvo_y_counts <= 32767);
        assert(std::abs(pt.acceleration_mms2) <= 40000.0f && "Mirror acceleration exceeds 40,000 mm/s^2!");
    }

    // 2. Bidirectional Raster Pattern
    std::vector<GalvoTrajectoryPoint> raster_traj;
    bool raster_ok = planner.plan_pattern_trajectory(
        AblationPattern::BIDIRECTIONAL_RASTER, targets, laser, raster_traj);
    assert(raster_ok && !raster_traj.empty());
    std::cout << "  - Bidirectional Raster Pattern: " << raster_traj.size() << " trajectory points generated\n";

    // 3. Perimeter Contour Pattern
    std::vector<GalvoTrajectoryPoint> contour_traj;
    bool contour_ok = planner.plan_pattern_trajectory(
        AblationPattern::PERIMETER_CONTOUR, targets, laser, contour_traj);
    assert(contour_ok && !contour_traj.empty());
    std::cout << "  - Perimeter Contour Pattern: " << contour_traj.size() << " trajectory points generated\n";

    std::cout << "[Test 3 PASSED]\n\n";
}

void test_closed_loop_hardware_ablation() {
    std::cout << "[Test 4] Testing Closed-Loop Sense -> Classify -> Act -> Verify with Hardware Telemetry...\n";

    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 48;
    recipe.tumor_type = TumorType::SOLID_NODULAR;
    recipe.tumor_center_um = {38.0f, 38.0f, 25.0f};
    recipe.tumor_radius_um = 12.0f;

    TissueComposer composer;
    TissueVolume sim_vol = composer.generate_phantom(recipe);

    SVOVolume volume(64, 64, 48, {1.2f, 1.2f, 1.2f});
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 48; ++z) {
                const auto s = sim_vol.get_sample(x, y, z);
                float db = s.backscatter_efficiency * 500.0f + 25.0f;
                volume.set_voxel(x, y, z, db);
            }
        }
    }

    auto bus = create_test_fpga_bus();
    auto vbus = std::dynamic_pointer_cast<VirtualFPGABus>(bus);
    if (vbus) {
        vbus->set_watchdog_timeout_ms(1000);
    }
    bus->reset_interlock();

    auto planner = std::make_shared<GalvoTrajectoryPlanner>();
    auto simulator = std::make_shared<FemtosecondAblationSimulator>();
    ClosedLoopSurgicalController controller(planner, simulator, bus);

    auto verification = controller.execute_resection_stage(volume, 1);

    std::cout << "  - Stage Index: " << verification.stage_index << "\n";
    std::cout << "  - Initial tumor voxels detected: " << verification.initial_tumor_voxels << "\n";
    std::cout << "  - Vaporized tumor voxels: " << verification.vaporized_tumor_voxels << "\n";
    std::cout << "  - Residual tumor voxels: " << verification.remaining_tumor_voxels << "\n";
    std::cout << "  - Margin clearance percentage: " << verification.margin_clearance_percentage << " %\n";
    std::cout << "  - Cryptographic signoff hash: " << verification.cryptographic_signoff_hash << "\n";

    assert(verification.vaporized_tumor_voxels > 0 && "Laser ablation failed to vaporize tumor voxels!");

    // Query hardware crater depth telemetry
    auto hw_telem = bus->get_crater_telemetry();
    std::cout << "  - Hardware crater depth logged: " << hw_telem.crater_depth_um << " um\n";
    std::cout << "  - Hardware optical energy delivered: " << hw_telem.energy_delivered_uj << " uJ\n";
    assert(hw_telem.crater_depth_um > 0 && "Hardware crater depth register must be non-zero!");

    std::cout << "[Test 4 PASSED]\n\n";
}

void benchmark_hardware_queue_throughput() {
    std::cout << "[Test 5] Benchmarking Hardware Galvo Queue Throughput (10,000 Commands)...\n";

    auto bus = create_test_fpga_bus();
    bus->reset_interlock();

    constexpr size_t num_cmds = 10000;
    std::vector<GalvoCommand> large_burst;
    large_burst.reserve(num_cmds);

    for (size_t i = 0; i < num_cmds; ++i) {
        GalvoCommand cmd;
        cmd.x_um = static_cast<float>((i % 100) * 10 - 500);
        cmd.y_um = static_cast<float>((i / 100) * 10 - 500);
        cmd.z_um = 200.0f;
        cmd.energy_uj = 2.0f;
        cmd.dwell_time_us = 50;
        cmd.is_positive_margin = true;
        large_burst.push_back(cmd);
    }

    const auto t0 = std::chrono::high_resolution_clock::now();
    bool ok = bus->submit_galvo_burst(large_burst);
    const auto t1 = std::chrono::high_resolution_clock::now();

    assert(ok && "Large burst submission failed!");
    const double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    const double cmd_rate_khz = (static_cast<double>(num_cmds) / (elapsed_ms * 0.001)) / 1000.0;

    std::cout << "  - Commands dispatched: " << num_cmds << "\n";
    std::cout << "  - Dispatch time: " << elapsed_ms << " ms\n";
    std::cout << "  - Effective throughput: " << cmd_rate_khz << " kHz (commands/sec)\n";

    assert(cmd_rate_khz > 50.0 && "Hardware queue throughput must exceed 50 kHz for real-time laser gating!");
    std::cout << "  - Throughput requirement (>50 kHz): PASSED [VERIFIED]\n";

    std::cout << "[Test 5 PASSED]\n\n";
}

void test_streaming_dirty_brick_closed_loop_bar0() {
    std::cout << "[Test 6] Testing Streaming 64^3 Dirty-Brick Closed-Loop + BAR0 FIFO Push...\n";

    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 80;
    recipe.depth_voxels = 64;
    recipe.tumor_type = TumorType::SOLID_NODULAR;
    recipe.tumor_center_um = {38.0f, 45.0f, 30.0f};
    recipe.tumor_radius_um = 14.0f;

    TissueComposer composer;
    TissueVolume sim_vol = composer.generate_phantom(recipe);

    SurgicalCore::Reconstruction::SVOVolume volume(64, 80, 64);
    for (uint32_t y = 0; y < 80; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 64; ++z) {
                const auto s = sim_vol.get_sample(x, y, z);
                volume.set_voxel(x, y, z, s.backscatter_efficiency * 500.0f + 25.0f);
            }
        }
    }

    auto bus = create_test_fpga_bus();
    auto vbus = std::dynamic_pointer_cast<VirtualFPGABus>(bus);
    if (vbus) {
        vbus->set_watchdog_timeout_ms(1000);
    }
    bus->reset_interlock();

    auto planner = std::make_shared<GalvoTrajectoryPlanner>();
    auto simulator = std::make_shared<FemtosecondAblationSimulator>();
    ClosedLoopSurgicalController controller(planner, simulator, bus);

    const auto report = controller.execute_streaming_closed_loop(volume, 4);
    std::cout << "  - Streaming 64^3 Slabs Processed: " << report.streaming_slabs_processed << "\n";
    std::cout << "  - BAR0 64-Bit Frames Pushed:      " << report.bar0_fifo_frames_pushed << "\n";
    std::cout << "  - Slab Loop Mean / p99 Latency:   " << report.mean_slab_loop_latency_ms
              << " ms / " << report.p99_slab_loop_latency_ms << " ms\n";

    assert(report.streaming_slabs_processed == 5); // (80 - 64)/4 + 1 = 5 rolling slabs
    assert(report.bar0_fifo_frames_pushed > 0);
    assert(report.p99_slab_loop_latency_ms <= 20.0f);
    std::cout << "[Test 6 PASSED]\n\n";
}

int main() {
    std::cout << "==================================================================\n";
    std::cout << "   SurgicalCore Laser Toolpath Planner & Galvo Hardware Queue Suite  \n";
    std::cout << "==================================================================\n\n";

    try {
        test_galvo_burst_fifo_integrity();
        test_interlock_safety_rejection();
        test_multi_pattern_trajectory_planning();
        test_closed_loop_hardware_ablation();
        benchmark_hardware_queue_throughput();
        test_streaming_dirty_brick_closed_loop_bar0();

        std::cout << "==================================================================\n";
        std::cout << "   ALL GALVO HARDWARE QUEUE TESTS PASSED (100% SUCCESS)          \n";
        std::cout << "==================================================================\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "EXCEPTION: " << ex.what() << "\n";
        return 1;
    }
}
