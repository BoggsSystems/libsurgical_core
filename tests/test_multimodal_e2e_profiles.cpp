#include "surgical_core/surgical_core.hpp"

#include <array>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <type_traits>
#include <vector>

#define SC_E2E_REQUIRE(cond)                                                                      \
    do {                                                                                          \
        if (!(cond)) {                                                                            \
            std::cerr << "[FATAL E2E CHECK FAILED] " #cond " at " << __FILE__ << ":" << __LINE__ \
                      << "\n";                                                                    \
            std::exit(1);                                                                         \
        }                                                                                         \
    } while (false)

namespace {

using SurgicalCore::ArmingValidationReport;
using SurgicalCore::BlackBox524BFrame;
using SurgicalCore::BlackBox524BRecorder;
using SurgicalCore::ExecutionTargetMode;
using SurgicalCore::HazardScenario;
using SurgicalCore::HazardVerificationResult;
using SurgicalCore::InterlockCause;
using SurgicalCore::OnnxContainerGuard;
using SurgicalCore::ProcedureProfileRunner;
using SurgicalCore::SteadyStateBenchmarkMetrics;
using SurgicalCore::WorkstationProfileConfig;

constexpr const char* kExpectedMicroUnetSha256 =
    "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e";

struct ProfileRunSummary {
    WorkstationProfileConfig    cfg;
    ArmingValidationReport      arming;
    SteadyStateBenchmarkMetrics steady;
    std::string                 vv_cert_sha256;
};

std::string extract_cert_field(const std::string& json, const std::string& key) {
    const std::string pat = "\"" + key + "\": \"";
    const size_t pos = json.find(pat);
    if (pos == std::string::npos) return {};
    const size_t start = pos + pat.size();
    const size_t end = json.find('"', start);
    if (end == std::string::npos) return {};
    return json.substr(start, end - start);
}

InterlockCause expected_modality_gate_cause(const std::string& profile_id) {
    if (profile_id == "oct_laser_microablation") {
        return InterlockCause::WATCHDOG_TIMEOUT;
    }
    if (profile_id == "ultrasound_hifu_ablation") {
        return InterlockCause::E_STOP_BUTTON;
    }
    if (profile_id == "fluorescence_robot_resection") {
        return InterlockCause::FOOT_PEDAL_RELEASE;
    }
    return InterlockCause::ECG_WINDOW_VETO;
}

} // namespace

int main() {
    static_assert(sizeof(BlackBox524BFrame) == 64,
                  "FDA 524B Zero-PHI telemetry frame must be an exact 64-byte cache line");
    static_assert(std::is_trivially_copyable_v<BlackBox524BFrame>,
                  "FDA 524B Zero-PHI telemetry frame must be trivially copyable");

    std::cout << "====================================================================================================\n";
    std::cout << "   SurgicalCore OS v1.0 Cross-Repo 4-Modality x 5-Hazard (20/20) End-to-End Verification Matrix     \n";
    std::cout << "====================================================================================================\n\n";

    const auto profile_ids = ProcedureProfileRunner::canonical_profile_ids();
    SC_E2E_REQUIRE(profile_ids.size() == 4U);

    // 1. Verify standalone embedded v2.0 JSON fallback parser & arming parity across all 4 profiles
    for (const auto& pid : profile_ids) {
        ProcedureProfileRunner fallback_runner;
        std::string err;
        const std::string embedded_json = ProcedureProfileRunner::embedded_canonical_profile_json(pid);
        SC_E2E_REQUIRE(!embedded_json.empty());
        SC_E2E_REQUIRE(fallback_runner.load_profile_json(embedded_json, err));
        SC_E2E_REQUIRE(fallback_runner.profile().profile_id == pid);
        SC_E2E_REQUIRE(fallback_runner.profile().schema_version == "2.0.0");
        SC_E2E_REQUIRE(fallback_runner.configure_and_arm(err));
        SC_E2E_REQUIRE(fallback_runner.arming_report().virtual_hil_armed);
        SC_E2E_REQUIRE(fallback_runner.arming_report().physical_silicon_vetoed);
    }

    const std::array<HazardScenario, 5> kAllScenarios = {
        HazardScenario::SUPRATHRESHOLD_MOTION_OR_FORCE,
        HazardScenario::ANATOMICAL_SDF_FLOOR_BREACH,
        HazardScenario::SENSOR_CONFIDENCE_DROPOUT,
        HazardScenario::BAR0_FRAME_PARITY_CORRUPTION,
        HazardScenario::MODALITY_SPECIFIC_HARDWARE_GATE
    };

    std::vector<ProfileRunSummary> profile_summaries;
    std::vector<HazardVerificationResult> all_hazard_results;
    profile_summaries.reserve(profile_ids.size());
    all_hazard_results.reserve(profile_ids.size() * kAllScenarios.size());

    // 2. Execute Full Closed-Loop Steady-State Benchmark + 5 End-to-End Hazards on Each Canonical Profile
    for (const auto& pid : profile_ids) {
        ProcedureProfileRunner runner;
        std::string err;
        SC_E2E_REQUIRE(runner.load_canonical_profile(pid, err));

        // Verify Bright-Line Liability Guardrail & ECDSA P-256 Technician AI Container Signing
        SC_E2E_REQUIRE(runner.configure_and_arm(err));
        const auto& arm = runner.arming_report();
        SC_E2E_REQUIRE(arm.virtual_hil_armed);
        SC_E2E_REQUIRE(arm.virtual_hil_reason == "OK");
        SC_E2E_REQUIRE(arm.physical_silicon_vetoed);
        SC_E2E_REQUIRE(arm.physical_silicon_reason == OnnxContainerGuard::kSyntheticSiliconVetoMsg);
        SC_E2E_REQUIRE(arm.computed_sha256_hex == kExpectedMicroUnetSha256);

        // Execute 25 Closed-Loop Steady-State Frames (Sensor Ring -> 3D ONNX -> d_SDF -> 64b PHY BAR0 -> 524B)
        const SteadyStateBenchmarkMetrics steady = runner.run_steady_state_benchmark(25U);
        SC_E2E_REQUIRE(steady.passed);
        SC_E2E_REQUIRE(steady.frames_executed == 25U);
        SC_E2E_REQUIRE(steady.phy_frames_dispatched == 25U);
        SC_E2E_REQUIRE(steady.real_onnx_weights_executed);
        SC_E2E_REQUIRE(steady.mean_loop_latency_ms < 12.0);
        SC_E2E_REQUIRE(steady.steady_state_min_sdf_um >=
                       static_cast<int32_t>(runner.profile().fpga_bar0_safety.min_sdf_floor_um));

        // Execute All 5 End-to-End ISO 14971 Hazard Scenarios
        for (const auto scen : kAllScenarios) {
            const HazardVerificationResult haz = runner.run_hazard_scenario(scen);
            SC_E2E_REQUIRE(haz.passed);
            SC_E2E_REQUIRE(haz.fault_clk_delta >= 1U && haz.fault_clk_delta <= 2U);
            SC_E2E_REQUIRE(haz.post_trip_pulses == 0U);
            SC_E2E_REQUIRE(haz.ledger_integrity_verified);
            SC_E2E_REQUIRE(haz.ecdsa_sig_verified);
            SC_E2E_REQUIRE(haz.vv_certificate_verified);

            if (scen == HazardScenario::SUPRATHRESHOLD_MOTION_OR_FORCE) {
                SC_E2E_REQUIRE(haz.latched_cause == InterlockCause::MOTION_WATCHDOG);
            } else if (scen == HazardScenario::ANATOMICAL_SDF_FLOOR_BREACH) {
                SC_E2E_REQUIRE(haz.latched_cause == InterlockCause::SDF_FLOOR_BREACH);
            } else if (scen == HazardScenario::SENSOR_CONFIDENCE_DROPOUT) {
                SC_E2E_REQUIRE(haz.latched_cause == InterlockCause::OPTICAL_FIBER_BREAK);
            } else if (scen == HazardScenario::BAR0_FRAME_PARITY_CORRUPTION) {
                SC_E2E_REQUIRE(haz.latched_cause == InterlockCause::FRAME_PARITY_ERROR);
            } else if (scen == HazardScenario::MODALITY_SPECIFIC_HARDWARE_GATE) {
                SC_E2E_REQUIRE(haz.latched_cause == expected_modality_gate_cause(pid));
            }

            all_hazard_results.push_back(haz);
        }

        // Verify 5-Link Hash-Chained Ledger & Zero-PHI 64-Byte Certificate Export
        const auto& recorder = runner.blackbox_recorder();
        SC_E2E_REQUIRE(recorder.verify_ledger_integrity());
        const auto ledger = recorder.get_ledger_snapshot();
        SC_E2E_REQUIRE(ledger.size() == 5U);
        for (size_t i = 1; i < ledger.size(); ++i) {
            SC_E2E_REQUIRE(ledger[i].prev_chain_hash_sha256 == ledger[i - 1].chain_hash_sha256);
        }

        const std::string cert_json = runner.export_vv_certificate_json();
        SC_E2E_REQUIRE(cert_json.find("SurgicalCore.OS.v1.0.VVComplianceCertificate") != std::string::npos);
        SC_E2E_REQUIRE(cert_json.find("\"frame_size_bytes\":64") != std::string::npos);
        SC_E2E_REQUIRE(cert_json.find("\"contains_phi\":false") != std::string::npos);
        SC_E2E_REQUIRE(cert_json.find("\"ledger_integrity_verified\":true") != std::string::npos);

        const std::string cert_sha = extract_cert_field(cert_json, "certificate_body_sha256");
        const std::string cert_sig = extract_cert_field(cert_json, "certificate_ecdsa_p256_sig_hex");
        SC_E2E_REQUIRE(BlackBox524BRecorder::verify_ecdsa_p256_hex(
            cert_sha, cert_sig, recorder.device_public_key_pem()));

        profile_summaries.push_back(ProfileRunSummary{
            runner.profile(),
            arm,
            steady,
            cert_sha
        });
    }

    SC_E2E_REQUIRE(profile_summaries.size() == 4U);
    SC_E2E_REQUIRE(all_hazard_results.size() == 20U);

    // 3. Print Summary Table 1: 4 Reference Modality Steady-State Closed-Loop Benchmarks
    std::cout << "[TABLE 1] 4 Reference Profiles - Closed-Loop Steady-State Benchmarks (SLA < 12.0 ms)\n";
    std::cout << "----------------------------------------------------------------------------------------------------\n";
    std::cout << std::left
              << std::setw(30) << "Profile ID"
              << std::setw(9)  << "Badge"
              << std::setw(7)  << "Src"
              << std::setw(7)  << "Slots"
              << std::setw(6)  << "PHY"
              << std::setw(9)  << "PacerHz"
              << std::setw(10) << "Mean(ms)"
              << std::setw(10) << "P99(ms)"
              << std::setw(10) << "d_SDF(um)"
              << "SiliconLock\n";
    std::cout << "----------------------------------------------------------------------------------------------------\n";

    for (const auto& s : profile_summaries) {
        std::cout << std::left << std::fixed << std::setprecision(3)
                  << std::setw(30) << s.cfg.profile_id
                  << std::setw(9)  << s.cfg.badge
                  << std::setw(7)  << (s.cfg.loaded_from_disk ? "DISK" : "EMBED")
                  << std::setw(7)  << s.steady.active_sensor_slots
                  << std::setw(6)  << static_cast<uint32_t>(s.steady.primary_phy_id)
                  << std::setw(9)  << s.steady.pacer_hz
                  << std::setw(10) << s.steady.mean_loop_latency_ms
                  << std::setw(10) << s.steady.p99_loop_latency_ms
                  << std::setw(10) << s.steady.steady_state_min_sdf_um
                  << (s.arming.physical_silicon_vetoed ? "VETOED [OK]" : "FAIL") << "\n";
    }
    std::cout << "----------------------------------------------------------------------------------------------------\n\n";

    // 4. Print Summary Table 2: 20/20 End-to-End Hardware Hazard & Cryptographic Ledger Matrix
    std::cout << "[TABLE 2] 20/20 End-to-End Multi-Modal ISO 14971 Hazard & FDA 524B Forensic Verification Matrix\n";
    std::cout << "----------------------------------------------------------------------------------------------------\n";
    std::cout << std::left
              << std::setw(4)  << "#"
              << std::setw(30) << "Profile"
              << std::setw(28) << "Scenario"
              << std::setw(21) << "Latched BAR0 Cause"
              << std::setw(6)  << "Clks"
              << std::setw(6)  << "Stray"
              << std::setw(12) << "ChainSHA"
              << "ECDSA\n";
    std::cout << "----------------------------------------------------------------------------------------------------\n";

    size_t idx = 1U;
    for (const auto& h : all_hazard_results) {
        std::cout << std::left
                  << std::setw(4)  << idx++
                  << std::setw(30) << h.profile_id
                  << std::setw(28) << h.scenario_name
                  << std::setw(21) << ProcedureProfileRunner::interlock_cause_label(h.latched_cause)
                  << std::setw(6)  << h.fault_clk_delta
                  << std::setw(6)  << h.post_trip_pulses
                  << std::setw(12) << h.ledger_entry_sha256.substr(0, 10)
                  << (h.ecdsa_sig_verified && h.vv_certificate_verified ? "PASS" : "FAIL") << "\n";
    }
    std::cout << "----------------------------------------------------------------------------------------------------\n";
    std::cout << "[VERIFIED] 4/4 Reference Profiles < 12.0 ms SLA | 20/20 Hazards <= 2 Clks, 0 Post-Trip Pulses\n";
    std::cout << "[VERIFIED] Bright-Line PHYSICAL_SILICON Synthetic ONNX Lockout | 64-Byte Zero-PHI ECDSA Ledger\n";
    std::cout << "====================================================================================================\n";

    return 0;
}
