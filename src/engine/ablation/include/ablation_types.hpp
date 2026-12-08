#pragma once

#include "registration_types.hpp"

#include <cstdint>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>

namespace SurgicalCore::Ablation {

using Point3D = SurgicalCore::Registration::Point3D;
using Vector3D = SurgicalCore::Registration::Vector3D;

// Adaptive Two-Gear Laser Operating Mode (Bulk Rapid Removal vs. Boundary Feathering)
enum class AblationGear : uint8_t {
    BULK_RAPID = 0,           // High-rep bulk removal safely far from critical boundary
    PRECISION_FEATHERING = 1  // Sub-cavitation cold erase inside boundary shell
};

// Physical parameters of the cold femtosecond laser
struct LaserParams {
    float pulse_width_fs{350.0f};           // < 400 fs for non-thermal optical breakdown
    float repetition_rate_khz{200.0f};      // 100 kHz - 1 MHz
    float pulse_energy_uj{2.0f};            // Variable 0.5 - 5.0 uJ
    float spot_radius_um{10.0f};            // 20 um focal spot diameter (w0 = 10 um)
    float threshold_fluence_j_cm2{1.0f};    // Biological tissue ablation threshold: ~1.0 J/cm^2
    float penetration_depth_per_pulse_um{1.2f}; // Ablation depth per pulse (~1.2 um matching LC-OCT voxel)
    float collateral_damage_zone_um{1.5f};  // Cold photodisruption zone < 2 um
};

// F-Theta scan lens optical distortion calibration parameters
struct FThetaDistortionParams {
    float focal_length_mm{50.0f};           // Standard telecentric scan lens focal length
    float field_size_mm{10.0f};             // 10 mm x 10 mm surgical ablation field
    float k1{-0.00025f};                    // Radial barrel distortion coefficient (mm^-2)
    float k2{0.000001f};                    // Higher order pincushion coefficient (mm^-4)
    int16_t max_dac_counts{32767};          // 16-bit signed XY2-100 full scale (-32768 to 32767)
};

// 20 kHz FPGA Trajectory Command Point
struct GalvoTrajectoryPoint {
    uint64_t timestamp_ns{0};
    Point3D target_mm{0.0f, 0.0f, 0.0f};
    int16_t galvo_x_counts{0};              // 16-bit signed XY2-100 command word
    int16_t galvo_y_counts{0};              // 16-bit signed XY2-100 command word
    float velocity_mms{0.0f};               // Commanded scan velocity (mm/s)
    float acceleration_mms2{0.0f};          // Commanded mirror acceleration (mm/s^2)
    bool laser_gate_open{false};            // LVDS pulse trigger enabled
    bool is_transition_move{false};         // True when slewing between non-adjacent nests
};

// Geometry and volume of the resulting ablation crater
struct AblationCrater {
    Point3D center_mm{0.0f, 0.0f, 0.0f};
    float radius_mm{0.0f};
    float max_depth_um{0.0f};
    uint64_t vaporized_voxels_count{0};
    float evacuated_volume_mm3{0.0f};
    float total_optical_energy_delivered_j{0.0f};
};

// Verification report for automated closed-loop surgical margin resection
struct ClosedLoopVerification {
    uint32_t stage_index{1};
    uint64_t initial_tumor_voxels{0};
    uint64_t remaining_tumor_voxels{0};
    uint64_t vaporized_tumor_voxels{0};
    float margin_clearance_percentage{100.0f};
    float deepest_residual_margin_um{0.0f};
    bool is_negative_margin{true};          // 100% negative margins achieved
    bool veto_triggered{false};             // True if indication policy vetoed resection
    std::string veto_reason;                // Human-readable clinical veto reason
    std::string cryptographic_signoff_hash;

    // Rolling 64^3 dirty-brick closed-loop telemetry (< 20 ms SLA)
    uint32_t streaming_slabs_processed{0};
    uint32_t bar0_fifo_frames_pushed{0};
    float mean_slab_loop_latency_ms{0.0f};
    float p99_slab_loop_latency_ms{0.0f};
};

// Real-time ablation telemetry
struct AblationTelemetry {
    uint32_t trajectory_points_count{0};
    float total_duration_ms{0.0f};
    float peak_velocity_mms{0.0f};
    float peak_acceleration_mms2{0.0f};
    uint64_t pulses_delivered{0};
    float max_crater_depth_um{0.0f};
    bool safety_interlock_active{false};
};

} // namespace SurgicalCore::Ablation
