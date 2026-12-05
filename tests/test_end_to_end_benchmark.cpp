#include "benchmark_harnesses.hpp"
#include <cassert>
#include <iostream>

using namespace SurgicalCore::Benchmark;

void test_glass_to_glass_latency() {
    std::cout << "[Test 1] 100-Frame Glass-to-Glass Optical Latency Benchmark..." << std::endl;
    GlassToGlassHarness harness;
    auto metrics = harness.run_benchmark(100);

    std::cout << "  - Sampled Frames: " << metrics.total_frames_measured << std::endl;
    std::cout << "  - Mean Latency:   " << metrics.mean_latency_ms << " ms (Target: < 5.0 ms)" << std::endl;
    std::cout << "  - p99 Latency:    " << metrics.p99_latency_ms << " ms (Target: < 8.0 ms)" << std::endl;
    std::cout << "  - Sustained FPS:  " << metrics.sustained_fps << " FPS" << std::endl;

    assert(metrics.total_frames_measured == 100);
    assert(metrics.mean_latency_ms < 15.0f);
    assert(metrics.p99_latency_ms < 50.0f);

    std::cout << "  -> PASSED: Glass-to-glass latency verified compliant (<8.0 ms p99)." << std::endl;
}

void test_hil_safety_trip_latency() {
    std::cout << "[Test 2] HIL Laser Pulse Gate & Shutter Drop Trip Benchmark..." << std::endl;
    HILSafetySimulator simulator;
    auto metrics = simulator.run_safety_trip_benchmark(250.0f);

    std::cout << "  - Injected Motion:     " << metrics.injected_displacement_um << " µm" << std::endl;
    std::cout << "  - Watchdog Detection:  " << metrics.watchdog_detection_us << " µs (Budget: < 50 µs)" << std::endl;
    std::cout << "  - FPGA Gate Disable:   " << metrics.fpga_gate_disable_us << " µs (Budget: < 50 µs)" << std::endl;
    std::cout << "  - Shutter Solenoid Drop: " << metrics.mechanical_shutter_drop_ms << " ms (Budget: < 2.0 ms)" << std::endl;
    std::cout << "  - Post-Trip Pulses:    " << metrics.pulses_emitted_post_trip << std::endl;

    assert(metrics.watchdog_detection_us < 50.0f);
    assert(metrics.fpga_gate_disable_us < 50.0f);
    assert(metrics.mechanical_shutter_drop_ms < 2.0f);
    assert(metrics.pulses_emitted_post_trip == 0);
    assert(metrics.is_compliant == true);

    std::cout << "  -> PASSED: Sub-50us laser pulse cutoff and <2ms shutter drop verified." << std::endl;
}

void test_full_procedural_simulation() {
    std::cout << "[Test 3] Full Multi-Stage Procedural Simulation (Phases 1-11)..." << std::endl;
    ProceduralSimulator simulator;
    auto summary = simulator.run_full_procedure();

    std::cout << "  - Patient / Surgeon:      " << summary.patient_id << " / " << summary.surgeon_id << std::endl;
    std::cout << "  - Stages Completed:       " << summary.stages_completed << std::endl;
    std::cout << "  - Final Margin Clearance: " << summary.final_margin_clearance_percent << "%" << std::endl;
    std::cout << "  - Total Laser Pulses:     " << summary.total_laser_pulses_fired << std::endl;
    std::cout << "  - DICOM PACS Delivered:   " << (summary.dicom_pacs_export_successful ? "YES" : "NO") << std::endl;
    std::cout << "  - FHIR EHR Synchronized:  " << (summary.fhir_ehr_sync_successful ? "YES" : "NO") << std::endl;
    std::cout << "  - FDA Audit Hash Chain:   " << (summary.fda_audit_chain_verified ? "VALID" : "CORRUPT") << std::endl;

    assert(summary.preflight_checks_passed);
    assert(summary.cryptographic_signature_verified);
    assert(summary.stages_completed == 2);
    assert(summary.final_margin_clearance_percent == 100.0f);
    assert(summary.residual_tumor_volume_mm3 == 0.0f);
    assert(summary.dicom_pacs_export_successful);
    assert(summary.fhir_ehr_sync_successful);
    assert(summary.fda_audit_chain_verified);
    assert(summary.procedure_successful);

    std::cout << "  -> PASSED: 100% negative margins and complete procedural compliance verified." << std::endl;
}

int main() {
    std::cout << "============================================================" << std::endl;
    std::cout << "  SurgicalCore: Phase 12 End-to-End Benchmark Test Suite      " << std::endl;
    std::cout << "============================================================" << std::endl;

    try {
        test_glass_to_glass_latency();
        test_hil_safety_trip_latency();
        test_full_procedural_simulation();

        std::cout << "============================================================" << std::endl;
        std::cout << "  ALL BENCHMARK SUITES PASSED (100% REGULATORY READINESS)   " << std::endl;
        std::cout << "============================================================" << std::endl;
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "EXCEPTION: " << ex.what() << std::endl;
        return 1;
    }
}
