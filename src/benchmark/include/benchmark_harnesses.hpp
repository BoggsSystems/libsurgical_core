#pragma once

#include "benchmark_types.hpp"
#include <memory>

namespace SurgicalCore::Benchmark {

class GlassToGlassHarness {
public:
    GlassToGlassHarness();
    ~GlassToGlassHarness() = default;

    // Runs N frames of end-to-end optical acquisition -> SVO -> Vulkan raymarching
    [[nodiscard]] GlassToGlassMetrics run_benchmark(uint32_t frame_count = 100);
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

    // Executes complete Mohs procedure from RFID badge-in to final PACS export
    [[nodiscard]] ProceduralSimulationSummary run_full_procedure();

    // Generates FDA 510(k) and IEC 62304 Verification Report
    [[nodiscard]] std::string generate_regulatory_report(
        const GlassToGlassMetrics& g2g,
        const HILSafetyMetrics& hil,
        const ProceduralSimulationSummary& sim) const;
};

} // namespace SurgicalCore::Benchmark
