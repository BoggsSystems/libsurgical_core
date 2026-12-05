#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace SurgicalCore::Benchmark {

// Glass-to-Glass Optical Latency Benchmark Metrics
struct GlassToGlassMetrics {
    uint32_t total_frames_measured{0};
    float min_latency_ms{0.0f};
    float mean_latency_ms{0.0f};
    float p99_latency_ms{0.0f};
    float max_latency_ms{0.0f};
    float sustained_fps{0.0f};

    // Subsystem latency breakdown (mean values in microseconds)
    float dma_transfer_us{0.0f};
    float k_space_reconstruction_us{0.0f};
    float svo_volume_update_us{0.0f};
    float raymarching_render_us{0.0f};

    bool is_compliant{false}; // True if mean < 5.0ms and p99 < 8.0ms
};

// Hardware-in-the-Loop (HIL) Safety Trip Latency Metrics
struct HILSafetyMetrics {
    uint64_t injection_timestamp_ns{0};
    float injected_displacement_um{0.0f};
    float watchdog_detection_us{0.0f};       // Time from motion to trip detection (< 50 us)
    float fpga_gate_disable_us{0.0f};         // Time from trip to pulse gating drop (< 50 us)
    float mechanical_shutter_drop_ms{0.0f};   // Physical solenoid drop (< 2.0 ms)
    uint32_t pulses_emitted_post_trip{0};    // Must be strictly 0
    bool is_compliant{false};
};

// Complete Procedural Simulation Summary (Phases 1-11 Unified)
struct ProceduralSimulationSummary {
    std::string patient_id;
    std::string surgeon_id;
    uint32_t stages_completed{0};
    float initial_tumor_volume_mm3{0.0f};
    float residual_tumor_volume_mm3{0.0f};
    float final_margin_clearance_percent{0.0f}; // Target: 100.0%
    uint32_t total_laser_pulses_fired{0};
    uint32_t total_ablation_craters{0};
    bool preflight_checks_passed{false};
    bool cryptographic_signature_verified{false};
    bool fda_audit_chain_verified{false};
    bool dicom_pacs_export_successful{false};
    bool fhir_ehr_sync_successful{false};
    bool procedure_successful{false};
};

} // namespace SurgicalCore::Benchmark
