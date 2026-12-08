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

// Glass-to-Laser Closed-Loop (< 20.0 ms De Novo Special Control #1) Benchmark Metrics
struct GlassToLaserClosedLoopMetrics {
    uint32_t total_cycles_measured{0};
    float optical_kerf_ribbon_acquire_ms{0.0f}; // Physical photon arrival window (e.g., 5.12 ms @ 200 kHz VCSEL, 0.51 ms @ 250 kHz LC-OCT)
    float dma_and_kspace_fft_ms{0.0f};          // Framegrabber DMA + k-space FFT & dispersion compensation
    float dirty_brick_ai_inference_ms{0.0f};    // Rolling 64x64x64 dirty-slab segmentation pass
    float marching_cubes_and_clearance_ms{0.0f};// Iso-surface extraction + 12-sector clearance audit
    float trajectory_and_bar0_fifo_ms{0.0f};    // Registration + 20 kHz planner + 64-bit BAR0 REG_FIFO_PUSH

    float compute_mean_ms{0.0f};
    float compute_p99_ms{0.0f};
    float end_to_end_mean_ms{0.0f};             // Photon arrival + full compute-to-FIFO (Target: <= 15.0 ms)
    float end_to_end_p99_ms{0.0f};              // Hard FDA De Novo p99 ceiling (Target: <= 20.0 ms)
    float end_to_end_max_ms{0.0f};
    uint32_t bar0_frames_dispatched{0};
    float live_kerf_snr_db{26.4f};              // Must remain >= 20.0 dB interlock floor
    bool real_neural_weights_executed{false};   // True when genuine 3D ONNX / TensorRT weights execute in-loop
    bool snr_interlock_verified{false};
    bool is_compliant{false};                   // True if mean <= 15.0 ms and p99 <= 20.0 ms
};

// Hardware-in-the-Loop (HIL) Safety Trip Latency Metrics
struct HILSafetyMetrics {
    uint64_t injection_timestamp_ns{0};
    float injected_displacement_um{0.0f};
    float oct_anchor_gate_period_us{100.0f};  // 10 kHz stationary-anchor OCT gate interval (replaces 8.33 ms 120 Hz camera)
    float aom_optical_blanking_us{0.38f};     // Downstream 50W free-space TeO2 AOM extinction (>52 dB; bypasses 400 us Tm tail)
    float worst_case_motion_to_blank_us{100.38f}; // Sampling window + AOM fall time (Budget: <= 105.0 us)
    float watchdog_detection_us{0.0f};        // FPGA / watchdog comparator execution (< 50 us)
    float fpga_gate_disable_us{0.0f};         // Time from comparator trip to AOM/gate drop (< 50 us)
    float mechanical_shutter_drop_ms{0.0f};   // Stage-2 physical solenoid drop (< 2.0 ms / <= 4.0 ms)
    uint32_t pulses_emitted_post_trip{0};     // Strictly 0 post-trip pulses accepted by BAR0 FIFO
    uint32_t worst_case_cough_pulses{1};      // <= 1 pulse during 100 us 10 kHz sample window on 100 mm/s cough
    bool aom_blanked_verified{false};         // REG_AOM_RF_STATE == BLANKED_SAFE verified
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
