#pragma once

#include "benchmark_types.hpp"
#include <memory>

namespace SurgicalCore::Benchmark {

enum class OpticalAcquisitionMode : uint8_t {
    LC_OCT_250KHZ = 0,     // Line-Field 250 kHz (SmartMohs: 0.512 ms kerf-ribbon photon wait)
    VCSEL_OCT_200KHZ = 1,  // Point-Scanned 200 kHz MEMS-VCSEL (CerviGuard/ESD: 5.120 ms 8x128 A-scan kerf ribbon)
    FDML_OCT_1600KHZ = 2   // Ultrahigh-Speed 1.6 MHz SS-OCT (Neuro/Ophthalmic: 0.640 ms 8x128 A-scan kerf ribbon)
};

class GlassToGlassHarness {
public:
    GlassToGlassHarness();
    ~GlassToGlassHarness() = default;

    // Runs N frames of end-to-end optical acquisition -> SVO -> Vulkan raymarching (Class B Display)
    [[nodiscard]] GlassToGlassMetrics run_benchmark(uint32_t frame_count = 100);
};

class GlassToLaserClosedLoopHarness {
public:
    GlassToLaserClosedLoopHarness();
    ~GlassToLaserClosedLoopHarness() = default;

    // Runs N cycles of end-to-end OCT Kerf Ribbon -> FFT -> 64^3 Dirty-Brick AI -> Mesh -> BAR0 Laser FIFO (< 20 ms SLA)
    [[nodiscard]] GlassToLaserClosedLoopMetrics run_benchmark(
        uint32_t cycle_count = 200,
        OpticalAcquisitionMode mode = OpticalAcquisitionMode::VCSEL_OCT_200KHZ);
};

class HILSafetySimulator {
public:
    HILSafetySimulator();
    ~HILSafetySimulator() = default;

    // Simulates sudden patient motion during 20 kHz active laser ablation
    [[nodiscard]] HILSafetyMetrics run_safety_trip_benchmark(float displacement_um = 250.0f);
};

class ProceduralSimulator {
public:
    ProceduralSimulator();
    ~ProceduralSimulator() = default;

    // Executes complete closed-loop surgical resection procedure from RFID badge-in to final PACS export
    [[nodiscard]] ProceduralSimulationSummary run_full_procedure();

    // Generates FDA 510(k) / De Novo and IEC 62304 Verification Report
    [[nodiscard]] std::string generate_regulatory_report(
        const GlassToGlassMetrics& g2g,
        const HILSafetyMetrics& hil,
        const ProceduralSimulationSummary& sim) const;

    [[nodiscard]] std::string generate_regulatory_report(
        const GlassToGlassMetrics& g2g,
        const GlassToLaserClosedLoopMetrics& g2l,
        const HILSafetyMetrics& hil,
        const ProceduralSimulationSummary& sim) const;
};

} // namespace SurgicalCore::Benchmark
