#include "surgical_core/surgical_core.hpp"
#include "surgical_core/c_api/surgical_core_c.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#ifndef SURGICAL_CORE_TEST_ROOT_DIR
#define SURGICAL_CORE_TEST_ROOT_DIR "."
#endif

#define SC_P4_REQUIRE(cond)                                                                        \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::cerr << "[PHASE 4 TEST FAILED] " #cond " at " << __FILE__ << ":" << __LINE__      \
                      << " (last_c_err='" << sc_last_error_message() << "')\n";                    \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

namespace {

using namespace SurgicalCore;

std::string resolve_micro_unet_path() {
    const std::vector<std::string> candidates = {
        std::string(SURGICAL_CORE_TEST_ROOT_DIR) + "/models/micro_unet3d_64.onnx",
        "models/micro_unet3d_64.onnx",
        "../models/micro_unet3d_64.onnx",
        "../../models/micro_unet3d_64.onnx",
        "/Users/jeffboggs/libsurgical_core/models/micro_unet3d_64.onnx"
    };
    for (const auto& c : candidates) {
        std::error_code ec;
        if (std::filesystem::exists(c, ec)) {
            return std::filesystem::canonical(c, ec).string();
        }
    }
    return candidates.front();
}

std::string json_escape_pem(const std::string& s) {
    std::ostringstream oss;
    for (unsigned char c : s) {
        switch (c) {
            case '"':  oss << "\\\""; break;
            case '\\': oss << "\\\\"; break;
            case '\n': oss << "\\n";  break;
            case '\r': oss << "\\r";  break;
            case '\t': oss << "\\t";  break;
            default:   oss << static_cast<char>(c); break;
        }
    }
    return oss.str();
}

std::string build_signed_workstation_packet_json(
    const std::string& onnx_path,
    const std::string& onnx_sha256,
    bool is_synthetic,
    const std::string& signoff_id,
    const std::string& tech_cert_pem,
    const std::string& tech_sig_hex,
    const std::string& execution_target_mode)
{
    std::ostringstream oss;
    oss << "{\n"
        << "  \"profile_id\": \"oem_signed_oct_profile\",\n"
        << "  \"indication_id\": \"oct_microablation_signed\",\n"
        << "  \"display_name\": \"OEM Root-CA Signed OCT Profile\",\n"
        << "  \"schema_version\": \"2.0.0\",\n"
        << "  \"execution_target_mode\": \"" << execution_target_mode << "\",\n"
        << "  \"sensor_slots\": [\n"
        << "    {\n"
        << "      \"slot_id\": 0,\n"
        << "      \"driver_id\": \"oct_volumetric\",\n"
        << "      \"rate_hz\": 30,\n"
        << "      \"dims\": [1, 64, 64, 64],\n"
        << "      \"voxel_um\": [15.0, 15.0, 10.0],\n"
        << "      \"min_confidence\": 0.80\n"
        << "    },\n"
        << "    {\n"
        << "      \"slot_id\": 1,\n"
        << "      \"driver_id\": \"stereo_rgbd_cv\",\n"
        << "      \"rate_hz\": 120,\n"
        << "      \"min_confidence\": 0.85\n"
        << "    }\n"
        << "  ],\n"
        << "  \"ai_container\": {\n"
        << "    \"onnx_uri\": \"" << json_escape_pem(onnx_path) << "\",\n"
        << "    \"onnx_sha256\": \"" << onnx_sha256 << "\",\n"
        << "    \"is_synthetic_benchmark_only\": " << (is_synthetic ? "true" : "false") << ",\n"
        << "    \"customer_liability_signoff_id\": \"" << signoff_id << "\",\n"
        << "    \"technician_cert_pem\": \"" << json_escape_pem(tech_cert_pem) << "\",\n"
        << "    \"technician_ecdsa_sig_hex\": \"" << tech_sig_hex << "\"\n"
        << "  },\n"
        << "  \"actuator_phys\": [\n"
        << "    {\n"
        << "      \"phy_id\": 0,\n"
        << "      \"driver_id\": \"xy2_100_galvo\",\n"
        << "      \"pacer_hz\": 20000,\n"
        << "      \"max_ch_c_counts\": 32000\n"
        << "    }\n"
        << "  ],\n"
        << "  \"fpga_bar0_safety\": {\n"
        << "    \"max_motion_um\": 75,\n"
        << "    \"min_sdf_floor_um\": 75,\n"
        << "    \"watchdog_timeout_ms\": 10,\n"
        << "    \"require_foot_pedal\": true,\n"
        << "    \"require_ecg_rwave_sync\": false\n"
        << "  }\n"
        << "}\n";
    return oss.str();
}

// ============================================================================
// PART 1: Complete C99/C11 ABI Lifecycle, Root-CA Pinning, SE(3) & Fault Vetoes
// ============================================================================
void test_c_abi_lifecycle_crypto_se3_and_524b_export() {
    std::cout << "[PHASE 4.1] Verifying C99 OEM SDK lifecycle, exception firewall, Root-CA pinning, SE(3) & 524B export...\n";

    SC_P4_REQUIRE(std::strcmp(sc_sdk_version(), "1.0.0") == 0);
    SC_P4_REQUIRE(std::strcmp(sc_status_string(SC_OK), "SC_OK") == 0);
    SC_P4_REQUIRE(sc_clear_trusted_authorities() == SC_OK);

    // NULL-safety across every C ABI function
    sc_appliance_destroy(nullptr);
    SC_P4_REQUIRE(sc_enroll_trusted_signer_pem(nullptr) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_enroll_trusted_signer_pem("") == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_enroll_trusted_signer_pem("-----BEGIN PUBLIC KEY-----\nNOT_VALID_BASE64\n-----END PUBLIC KEY-----") == SC_ERR_CRYPTO_VETO);

    SC_P4_REQUIRE(sc_load_canonical_profile(nullptr, "oct_laser_microablation") == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_load_workstation_packet_json(nullptr, "{}") == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_configure_and_arm(nullptr) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_step_closed_loop_tick(nullptr, nullptr) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_export_524b_certificate_json(nullptr, nullptr, 0, nullptr) == SC_ERR_INVALID_ARGUMENT);

    // Wire-frame helper parity verification across all 6 PHYs and all 64 bit positions
    for (uint8_t phy = 0; phy < 6U; ++phy) {
        const uint64_t raw = sc_pack_actuator_frame64(
            phy, static_cast<uint8_t>(phy & 0x07U), true, static_cast<uint8_t>(phy + 5U), -1400, 2100, 12500);
        SC_P4_REQUIRE(sc_verify_actuator_frame_parity(raw) == 1);
        for (uint32_t b = 0; b < 64U; ++b) {
            SC_P4_REQUIRE(sc_verify_actuator_frame_parity(raw ^ (1ULL << b)) == 0);
        }
    }

    sc_appliance_handle_t* app = sc_appliance_create();
    SC_P4_REQUIRE(app != nullptr);

    // State-order & argument validation checks
    sc_tick_telemetry_t telem{};
    SC_P4_REQUIRE(sc_configure_and_arm(app) == SC_ERR_NOT_LOADED);
    SC_P4_REQUIRE(sc_step_closed_loop_tick(app, &telem) == SC_ERR_NOT_ARMED);
    SC_P4_REQUIRE(sc_load_canonical_profile(app, nullptr) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_load_canonical_profile(app, "nonexistent_modality_xyz") == SC_ERR_PROFILE_NOT_FOUND);
    SC_P4_REQUIRE(std::strlen(sc_last_error_message()) > 0U);
    SC_P4_REQUIRE(sc_load_workstation_packet_json(app, nullptr) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_load_workstation_packet_json(app, "{broken_json") == SC_ERR_JSON_PARSE);

    // Root-CA X.509 negative and positive arming enforcement
    const std::string onnx_path = resolve_micro_unet_path();
    const std::string onnx_sha  = AI::OnnxContainerGuard::compute_file_sha256_hex(onnx_path);
    SC_P4_REQUIRE(onnx_sha.size() == 64U);

    std::string ca_priv, ca_pub, ca_cert;
    SC_P4_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(ca_priv, ca_pub));
    SC_P4_REQUIRE(AI::OnnxContainerGuard::issue_x509_cert_p256_pem(
        "Boggs Systems Medical Root CA", ca_pub, "Boggs Systems Medical Root CA", ca_priv, /*is_ca=*/true, ca_cert));

    std::string tech_priv, tech_pub, tech_cert;
    SC_P4_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(tech_priv, tech_pub));
    SC_P4_REQUIRE(AI::OnnxContainerGuard::issue_x509_cert_p256_pem(
        "OEM Clinical Provisioning Engineer", tech_pub, "Boggs Systems Medical Root CA", ca_priv, /*is_ca=*/false, tech_cert));

    std::string rogue_priv, rogue_pub, rogue_cert;
    SC_P4_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(rogue_priv, rogue_pub));
    SC_P4_REQUIRE(AI::OnnxContainerGuard::issue_x509_cert_p256_pem(
        "Untrusted Rogue Signer", rogue_pub, "Untrusted Rogue Signer", rogue_priv, /*is_ca=*/false, rogue_cert));

    SC_P4_REQUIRE(sc_enroll_trusted_signer_pem(ca_cert.c_str()) == SC_OK);

    // 1) Unsigned canonical profile MUST be vetoed while Root-CA is enrolled
    SC_P4_REQUIRE(sc_load_canonical_profile(app, "oct_laser_microablation") == SC_OK);
    SC_P4_REQUIRE(sc_configure_and_arm(app) == SC_ERR_CRYPTO_VETO);

    // 2) Packet signed by untrusted rogue certificate MUST be vetoed
    const std::string rogue_sig = AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
        onnx_sha, "OEM-SIGNOFF-ROGUE", rogue_priv);
    const std::string rogue_json = build_signed_workstation_packet_json(
        onnx_path, onnx_sha, /*is_synthetic=*/false, "OEM-SIGNOFF-ROGUE", rogue_cert, rogue_sig, "PHYSICAL_SILICON");
    SC_P4_REQUIRE(sc_load_workstation_packet_json(app, rogue_json.c_str()) == SC_OK);
    SC_P4_REQUIRE(sc_configure_and_arm(app) == SC_ERR_CRYPTO_VETO);

    // 3) Synthetic benchmark ONNX container targeting PHYSICAL_SILICON MUST trigger BRIGHT_LINE_VETO even if Root-CA signed
    const std::string valid_synth_sig = AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
        onnx_sha, "OEM-SIGNOFF-SYNTH", tech_priv);
    const std::string synth_silicon_json = build_signed_workstation_packet_json(
        onnx_path, onnx_sha, /*is_synthetic=*/true, "OEM-SIGNOFF-SYNTH", tech_cert, valid_synth_sig, "PHYSICAL_SILICON");
    SC_P4_REQUIRE(sc_load_workstation_packet_json(app, synth_silicon_json.c_str()) == SC_OK);
    SC_P4_REQUIRE(sc_configure_and_arm(app) == SC_ERR_BRIGHT_LINE_VETO);

    // 4) Valid Root-CA-certified non-synthetic packet MUST arm cleanly
    const std::string valid_prod_sig = AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
        onnx_sha, "OEM-SIGNOFF-PROD-001", tech_priv);
    const std::string prod_json = build_signed_workstation_packet_json(
        onnx_path, onnx_sha, /*is_synthetic=*/false, "OEM-SIGNOFF-PROD-001", tech_cert, valid_prod_sig, "PHYSICAL_SILICON");
    SC_P4_REQUIRE(sc_load_workstation_packet_json(app, prod_json.c_str()) == SC_OK);
    SC_P4_REQUIRE(sc_configure_and_arm(app) == SC_OK);

    // Clear Root-CA pinning and verify nominal canonical profile + SE(3) + Registration Veto + 524B Export
    SC_P4_REQUIRE(sc_clear_trusted_authorities() == SC_OK);
    SC_P4_REQUIRE(sc_load_canonical_profile(app, "fluorescence_robot_resection") == SC_OK);
    SC_P4_REQUIRE(sc_set_max_registration_error_um(app, -5.0f) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_set_max_registration_error_um(app, std::numeric_limits<float>::quiet_NaN()) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_set_max_registration_error_um(app, 65.0f) == SC_OK);
    SC_P4_REQUIRE(sc_configure_and_arm(app) == SC_OK);

    sc_tick_telemetry_t base_tick{};
    SC_P4_REQUIRE(sc_step_closed_loop_tick(app, &base_tick) == SC_OK);
    SC_P4_REQUIRE(base_tick.actuation_gate == 1U);
    SC_P4_REQUIRE(base_tick.registration_veto_triggered == 0U);
    SC_P4_REQUIRE(base_tick.frame_parity_ok == 1U);

    // Reject non-rigid / NaN SE(3) transforms
    const float bad_nan_se3[16] = {
        1.0f, 0.0f, 0.0f, std::numeric_limits<float>::quiet_NaN(),
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    const float bad_reflection_se3[16] = {
        -1.0f, 0.0f, 0.0f, 0.0f,
         0.0f, 1.0f, 0.0f, 0.0f,
         0.0f, 0.0f, 1.0f, 0.0f,
         0.0f, 0.0f, 0.0f, 1.0f
    };
    SC_P4_REQUIRE(sc_set_world_to_actuator_se3(app, nullptr) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_set_world_to_actuator_se3(app, bad_nan_se3) == SC_ERR_INVALID_SE3_TRANSFORM);
    SC_P4_REQUIRE(sc_set_world_to_actuator_se3(app, bad_reflection_se3) == SC_ERR_INVALID_SE3_TRANSFORM);

    // Apply rigid SE(3) transform (+4.0, -3.0, +2.0 mm translation) and verify kinematic shift
    const float valid_se3[16] = {
        1.0f, 0.0f, 0.0f,  4.0f,
        0.0f, 1.0f, 0.0f, -3.0f,
        0.0f, 0.0f, 1.0f,  2.0f,
        0.0f, 0.0f, 0.0f,  1.0f
    };
    SC_P4_REQUIRE(sc_set_world_to_actuator_se3(app, valid_se3) == SC_OK);

    sc_tick_telemetry_t shifted_tick{};
    SC_P4_REQUIRE(sc_step_closed_loop_tick(app, &shifted_tick) == SC_OK);
    SC_P4_REQUIRE(std::fabs(shifted_tick.target_actuator_mm[0] - (shifted_tick.target_world_mm[0] + 4.0f)) < 1.0e-3f);
    SC_P4_REQUIRE(std::fabs(shifted_tick.target_actuator_mm[1] - (shifted_tick.target_world_mm[1] - 3.0f)) < 1.0e-3f);
    SC_P4_REQUIRE(std::fabs(shifted_tick.target_actuator_mm[2] - (shifted_tick.target_world_mm[2] + 2.0f)) < 1.0e-3f);

    // Inject suprathreshold registration residual (> 65.0 um) -> verify SAF-01 cutoff veto
    SC_P4_REQUIRE(sc_inject_registration_residual_um(app, -1.0f) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_inject_registration_residual_um(app, 210.0f) == SC_OK);

    sc_tick_telemetry_t veto_tick{};
    SC_P4_REQUIRE(sc_step_closed_loop_tick(app, &veto_tick) == SC_ERR_SAFETY_VETO);
    SC_P4_REQUIRE(veto_tick.registration_veto_triggered == 1U);
    SC_P4_REQUIRE(veto_tick.interlock_tripped == 1U);
    SC_P4_REQUIRE(veto_tick.actuation_gate == 0U);
    SC_P4_REQUIRE(veto_tick.ch_c == 0U);
    SC_P4_REQUIRE(veto_tick.registration_residual_um >= 210.0f);

    // Test out-of-range buffer capacities and valid 524B JSON certificate export
    size_t required_bytes = 0U;
    char tiny_buf[16]{};
    SC_P4_REQUIRE(sc_export_524b_certificate_json(app, nullptr, 64U, &required_bytes) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_export_524b_certificate_json(app, tiny_buf, SC_MAX_EXPORT_BUFFER_CAP + 1U, &required_bytes) == SC_ERR_INVALID_ARGUMENT);
    SC_P4_REQUIRE(sc_export_524b_certificate_json(app, tiny_buf, sizeof(tiny_buf), &required_bytes) == SC_ERR_BUFFER_TOO_SMALL);
    SC_P4_REQUIRE(required_bytes > sizeof(tiny_buf));

    size_t queried_cap = 0U;
    SC_P4_REQUIRE(sc_export_524b_certificate_json(app, nullptr, 0U, &queried_cap) == SC_OK);
    SC_P4_REQUIRE(queried_cap == required_bytes);

    std::vector<char> cert_buf(queried_cap, '\0');
    size_t written_len = 0U;
    SC_P4_REQUIRE(sc_export_524b_certificate_json(app, cert_buf.data(), cert_buf.size(), &written_len) == SC_OK);
    SC_P4_REQUIRE(written_len + 1U == queried_cap);
    const std::string cert_str(cert_buf.data(), written_len);
    SC_P4_REQUIRE(cert_str.find("BEGIN PUBLIC KEY") != std::string::npos);
    SC_P4_REQUIRE(cert_str.find("total_frames_recorded") != std::string::npos);

    sc_appliance_destroy(app);
}

// ============================================================================
// PART 2: Deterministic Adversarial / Fuzz Stress Harness (2,900+ Mutated Inputs)
// ============================================================================
size_t fuzz_workstation_profile_json_parser(std::mt19937_64& rng) {
    sc_appliance_handle_t* app = sc_appliance_create();
    SC_P4_REQUIRE(app != nullptr);

    const std::string valid_base =
        Benchmark::ProcedureProfileRunner::embedded_canonical_profile_json("oct_laser_microablation");
    SC_P4_REQUIRE(!valid_base.empty());

    size_t cases_executed = 0U;

    // 1) Deterministic structural attacks (deep nesting, NaN/Inf, unescaped control chars, schema corruptions)
    const std::vector<std::string> curated_attacks = {
        "",
        "   \t\r\n  ",
        "null",
        "[]",
        "12345",
        "\"not_an_object\"",
        std::string(512U, '[') + std::string(512U, ']'),
        std::string(4000U, '{'),
        "{\"profile_id\":\"x\",\"rate\":NaN}",
        "{\"profile_id\":\"x\",\"rate\":Infinity}",
        "{\"profile_id\":\"x\",\"rate\":-Infinity}",
        "{\"profile_id\":\"\x01\x07\x1f\"}",
        "{\"profile_id\":\"\\uZZZZ\"}",
        "{\"profile_id\":\"\\u12\"}",
        "{\"profile_id\":\"unterminated\\",
        "{\"profile_id\":\"p\",\"sensor_slots\":[],\"ai_container\":{},\"actuator_phys\":[]}",
        "{\"profile_id\":\"p\",\"sensor_slots\":[{}],\"ai_container\":{\"onnx_uri\":\"x\",\"onnx_sha256\":\"short\"},\"actuator_phys\":[{}]}",
        "{\"profile_id\":\"p\",\"sensor_slots\":[{}],\"ai_container\":{\"onnx_uri\":\"x\",\"onnx_sha256\":\"" + std::string(64U, 'z') + "\"},\"actuator_phys\":[{}],\"fpga_bar0_safety\":\"bad\"}"
    };

    for (const auto& payload : curated_attacks) {
        SC_P4_REQUIRE(sc_load_workstation_packet_json(app, payload.c_str()) != SC_OK);
        ++cases_executed;
    }

    // 2) Truncated prefixes of canonical JSON (200 points across the payload)
    for (size_t i = 0U; i < 200U; ++i) {
        const size_t cut = ((i + 1U) * (valid_base.size() - 2U)) / 201U;
        const std::string truncated = valid_base.substr(0U, std::max<size_t>(1U, cut));
        SC_P4_REQUIRE(sc_load_workstation_packet_json(app, truncated.c_str()) != SC_OK);
        ++cases_executed;
    }

    // 3) Deep bracket/brace nesting bombs from depth 65 up to 2,500
    for (size_t d = 65U; d <= 2565U; d += 25U) {
        std::string bomb = "{\"a\":";
        bomb.append(d, '[');
        bomb.append("0");
        bomb.append(d, ']');
        bomb.push_back('}');
        SC_P4_REQUIRE(sc_load_workstation_packet_json(app, bomb.c_str()) == SC_ERR_JSON_PARSE);
        ++cases_executed;
    }

    // 4) 450 PRNG byte-stream & mutated JSON inputs (random byte corruptions, embedded NULs, huge numbers)
    for (size_t i = 0U; i < 450U; ++i) {
        std::string mutated;
        const uint64_t mode = i % 3U;
        if (mode == 0U) {
            // Pure random non-NUL byte stream (guaranteed not to be a valid v2.0 profile object)
            const size_t len = 1U + static_cast<size_t>(rng() % 512U);
            mutated.resize(len);
            for (size_t k = 0U; k < len; ++k) {
                uint8_t b = static_cast<uint8_t>((rng() % 255U) + 1U);
                mutated[k] = static_cast<char>(b);
            }
        } else if (mode == 1U) {
            // Mutate canonical JSON by injecting syntax-breaking tokens / embedded NULs / huge exponents
            mutated = valid_base;
            const size_t pos = static_cast<size_t>(rng() % (mutated.size() / 2U));
            mutated.replace(pos, std::min<size_t>(16U, mutated.size() - pos), "{{{[[[\x02NaN1e999999");
        } else {
            // Corrupt required 64-char onnx_sha256 length or delete fpga_bar0_safety key
            mutated = valid_base;
            const size_t key_pos = mutated.find("\"fpga_bar0_safety\"");
            if (key_pos != std::string::npos) {
                mutated.replace(key_pos, 18U, "\"corrupted_safety\"");
            }
        }

        SC_P4_REQUIRE(sc_load_workstation_packet_json(app, mutated.c_str()) != SC_OK);
        ++cases_executed;
    }

    // Prove parser recovers cleanly after 760+ adversarial attacks
    SC_P4_REQUIRE(sc_load_workstation_packet_json(app, valid_base.c_str()) == SC_OK);
    sc_appliance_destroy(app);
    return cases_executed;
}

size_t fuzz_onnx_container_guard_validators(std::mt19937_64& rng) {
    AI::OnnxContainerGuard::clear_trusted_authorities();

    const std::string onnx_path = resolve_micro_unet_path();
    const std::string valid_sha = AI::OnnxContainerGuard::compute_file_sha256_hex(onnx_path);
    SC_P4_REQUIRE(valid_sha.size() == 64U);

    std::string ca_priv, ca_pub, ca_cert;
    SC_P4_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(ca_priv, ca_pub));
    SC_P4_REQUIRE(AI::OnnxContainerGuard::issue_x509_cert_p256_pem(
        "Fuzz Root CA", ca_pub, "Fuzz Root CA", ca_priv, true, ca_cert));
    SC_P4_REQUIRE(AI::OnnxContainerGuard::enroll_trusted_signer_pubkey_pem(ca_cert));

    std::string leaf_priv, leaf_pub, leaf_cert;
    SC_P4_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(leaf_priv, leaf_pub));
    SC_P4_REQUIRE(AI::OnnxContainerGuard::issue_x509_cert_p256_pem(
        "Fuzz Leaf Signer", leaf_pub, "Fuzz Root CA", ca_priv, false, leaf_cert));
    const std::string valid_sig = AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
        valid_sha, "FUZZ-SIGNOFF", leaf_priv);
    SC_P4_REQUIRE(!valid_sig.empty());

    size_t cases_executed = 0U;

    // 1) 250 adversarial ECDSA hex signature mutations (odd lengths, non-hex, bit flips, truncated DER, oversized)
    for (size_t i = 0U; i < 250U; ++i) {
        std::string bad_sig;
        switch (i % 5U) {
            case 0U: // Odd length
                bad_sig = valid_sig.substr(0U, 1U + (i % (valid_sig.size() - 1U)) | 1U);
                if ((bad_sig.size() & 1U) == 0U) bad_sig.push_back('a');
                break;
            case 1U: // Non-hex characters & embedded NUL
                bad_sig = valid_sig;
                bad_sig[i % bad_sig.size()] = (i & 1U) ? 'G' : '\0';
                break;
            case 2U: // Bit-flipped valid DER signature payload
                bad_sig = valid_sig;
                {
                    const size_t idx = (bad_sig.size() / 2U) + (i % (bad_sig.size() / 2U));
                    bad_sig[idx] = (bad_sig[idx] == 'f') ? 'e' : 'f';
                }
                break;
            case 3U: // Truncated ASN.1 DER prefix
                bad_sig = valid_sig.substr(0U, (i % 16U) * 2U);
                break;
            default: // Huge garbage hex buffer (16 KiB)
                bad_sig.assign(16384U, 'a');
                break;
        }
        SC_P4_REQUIRE(!AI::OnnxContainerGuard::verify_ecdsa_p256_sig_hex(
            valid_sha + ":FUZZ-SIGNOFF", bad_sig, leaf_pub));
        ++cases_executed;
    }

    // 2) 250 adversarial PEM / X.509 certificate & public-key fuzz payloads
    for (size_t i = 0U; i < 250U; ++i) {
        std::string bad_pem;
        if ((i % 3U) == 0U) {
            // Corrupted base64 inside PEM armor
            const size_t body_len = 8U + static_cast<size_t>(rng() % 256U);
            std::string body(body_len, '\0');
            for (size_t k = 0U; k < body_len; ++k) {
                body[k] = static_cast<char>(rng() & 0xFFU);
            }
            bad_pem = "-----BEGIN CERTIFICATE-----\n" + body + "\n-----END CERTIFICATE-----\n";
        } else if ((i % 3U) == 1U) {
            // Truncated valid X.509 certificate PEM
            const size_t cut = 1U + (i % (leaf_cert.size() - 2U));
            bad_pem = leaf_cert.substr(0U, cut);
        } else {
            // Raw random PRNG binary blob with embedded NULs
            const size_t len = 1U + static_cast<size_t>(rng() % 300U);
            bad_pem.resize(len);
            for (size_t k = 0U; k < len; ++k) {
                bad_pem[k] = static_cast<char>(rng() & 0xFFU);
            }
        }
        SC_P4_REQUIRE(!AI::OnnxContainerGuard::enroll_trusted_signer_pubkey_pem(bad_pem));
        SC_P4_REQUIRE(!AI::OnnxContainerGuard::verify_x509_cert_signed_by_authority(bad_pem, ca_cert));
        ++cases_executed;
    }

    // 3) 200 adversarial OnnxContainerManifest permutations in PHYSICAL_SILICON mode
    for (size_t i = 0U; i < 200U; ++i) {
        AI::OnnxContainerManifest m{};
        m.onnx_path                   = onnx_path;
        m.expected_sha256_hex         = valid_sha;
        m.is_synthetic_benchmark_only = false;
        m.customer_signoff_id         = "FUZZ-SIGNOFF";
        m.technician_cert_pem         = leaf_cert;
        m.technician_ecdsa_sig_hex    = valid_sig;

        switch (i % 5U) {
            case 0U:
                m.is_synthetic_benchmark_only = true; // Bright-line silicon veto
                break;
            case 1U:
                m.expected_sha256_hex[i % 64U] = (m.expected_sha256_hex[i % 64U] == '0') ? '1' : '0';
                break;
            case 2U:
                m.technician_ecdsa_sig_hex.clear();
                break;
            case 3U:
                m.customer_signoff_id = "TAMPERED-SIGNOFF-" + std::to_string(i);
                break;
            default:
                m.onnx_path = "/nonexistent/fuzz_path_" + std::to_string(i) + ".onnx";
                break;
        }

        std::string reason;
        SC_P4_REQUIRE(!AI::OnnxContainerGuard::validate_for_arming(
            m, AI::ExecutionTargetMode::PHYSICAL_SILICON, reason));
        SC_P4_REQUIRE(!reason.empty());
        ++cases_executed;
    }

    AI::OnnxContainerGuard::clear_trusted_authorities();
    return cases_executed;
}

size_t fuzz_udp_10gbe_sc10_wire_parser(std::mt19937_64& rng) {
    HAL::Udp10GbeDriverConfig cfg{};
    cfg.bind_ipv4       = "127.0.0.1";
    cfg.bind_port       = 0;
    cfg.max_frame_bytes = 65536U;
    cfg.spawn_rx_thread = false;

    HAL::Udp10GbeSensorDriver driver(cfg);
    SC_P4_REQUIRE(driver.start());
    const uint16_t port = driver.bound_port();
    SC_P4_REQUIRE(port > 0U);

    const int tx_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    SC_P4_REQUIRE(tx_fd >= 0);

    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port   = htons(port);
    SC_P4_REQUIRE(::inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr) == 1);

    size_t cases_executed = 0U;

    auto send_and_drain = [&](const void* data, size_t len) {
        const ssize_t sent = ::sendto(
            tx_fd, data, len, 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
        SC_P4_REQUIRE(sent == static_cast<ssize_t>(len));
        for (int attempt = 0; attempt < 50; ++attempt) {
            if (driver.drain_socket_nonblocking() > 0U) {
                break;
            }
            ::usleep(100);
        }
    };

    // 1) 72 truncated sub-header datagrams (1 .. 71 bytes; 0-byte UDP skipped on macOS) + bad magic
    for (size_t len = 1U; len < sizeof(HAL::Udp10GbePacketHeader); ++len) {
        std::vector<uint8_t> buf(len, 0xA5U);
        if (len >= 4U) {
            std::memcpy(buf.data(), "SC10", 4U);
        }
        send_and_drain(buf.data(), buf.size());
        ++cases_executed;
    }

    // 2) 680 malformed "SC10" headers (uint32 wraparound offsets, huge lengths, out-of-range frags, random bytes)
    for (size_t i = 0U; i < 680U; ++i) {
        std::vector<uint8_t> pkt(sizeof(HAL::Udp10GbePacketHeader) + 64U, 0U);
        HAL::Udp10GbePacketHeader hdr{};
        std::memcpy(hdr.magic, "SC10", 4U);
        hdr.frame_seq          = 1000ULL + i;
        hdr.hw_timestamp_ns    = 123456ULL;
        hdr.frag_idx           = 0U;
        hdr.total_frags        = 1U;
        hdr.frag_offset_bytes  = 0U;
        hdr.frag_payload_bytes = 64U;
        hdr.total_frame_bytes  = 64U;
        hdr.modality_code      = 0U;
        hdr.dtype_code         = 0U;
        hdr.confidence         = 0.95f;

        switch (i % 8U) {
            case 0U: // Bad magic
                hdr.magic[3] = 'X';
                break;
            case 1U: // total_frags == 0
                hdr.total_frags = 0U;
                break;
            case 2U: // total_frags > kMaxFragmentsPerFrame (4096)
                hdr.total_frags = 5000U + static_cast<uint16_t>(i % 10000U);
                break;
            case 3U: // frag_idx >= total_frags
                hdr.total_frags = 4U;
                hdr.frag_idx    = 4U + static_cast<uint16_t>(i % 100U);
                break;
            case 4U: // frag_payload_bytes exceeds datagram payload bytes
                hdr.frag_payload_bytes = 4096U;
                hdr.total_frame_bytes  = 4096U;
                break;
            case 5U: // total_frame_bytes exceeds pre-allocated slab size (65536)
                hdr.total_frame_bytes = 128U * 1024U * 1024U;
                break;
            case 6U: // 32-bit integer overflow attempt on frag_offset_bytes + frag_payload_bytes
                hdr.frag_offset_bytes  = 0xFFFFFFF0U;
                hdr.frag_payload_bytes = 32U;
                hdr.total_frame_bytes  = 1024U;
                break;
            default: // Pure random PRNG datagram bytes
                for (auto& b : pkt) {
                    b = static_cast<uint8_t>(rng() & 0xFFU);
                }
                if (pkt.size() >= 4U && std::memcmp(pkt.data(), "SC10", 4U) == 0) {
                    pkt[0] = 'Z';
                }
                break;
        }

        if ((i % 8U) != 7U) {
            std::memcpy(pkt.data(), &hdr, sizeof(hdr));
        }
        send_and_drain(pkt.data(), pkt.size());
        ++cases_executed;
    }

    HAL::SensorFramePacket out_pkt{};
    SC_P4_REQUIRE(!driver.poll_next_packet(out_pkt));
    SC_P4_REQUIRE(driver.frames_reassembled() == 0ULL);
    SC_P4_REQUIRE(driver.invalid_or_dropped_packets() >= 700ULL);

    // Prove driver state machine is completely healthy (zero DoS wedging) by sending 1 valid SC10 packet
    std::vector<uint8_t> good_pkt(sizeof(HAL::Udp10GbePacketHeader) + 128U, 0x42U);
    HAL::Udp10GbePacketHeader good_hdr{};
    std::memcpy(good_hdr.magic, "SC10", 4U);
    good_hdr.frame_seq          = 999999ULL;
    good_hdr.hw_timestamp_ns    = 777777ULL;
    good_hdr.frag_idx           = 0U;
    good_hdr.total_frags        = 1U;
    good_hdr.frag_offset_bytes  = 0U;
    good_hdr.frag_payload_bytes = 128U;
    good_hdr.total_frame_bytes  = 128U;
    good_hdr.dims[0]            = 32U;
    good_hdr.voxel_um[0]        = 15.0f;
    good_hdr.confidence         = 0.98f;
    std::memcpy(good_pkt.data(), &good_hdr, sizeof(good_hdr));
    send_and_drain(good_pkt.data(), good_pkt.size());

    SC_P4_REQUIRE(driver.poll_next_packet(out_pkt));
    SC_P4_REQUIRE(out_pkt.header.frame_seq == 999999ULL);
    SC_P4_REQUIRE(out_pkt.header.data_bytes == 128U);

    ::close(tx_fd);
    driver.stop();
    return cases_executed;
}

size_t fuzz_blackbox_524b_wal_recovery_parser(std::mt19937_64& rng) {
    namespace fs = std::filesystem;
    const fs::path tmp_dir = fs::temp_directory_path() / ("sc_phase4_wal_fuzz_" + std::to_string(::getpid()));
    fs::create_directories(tmp_dir);

    const fs::path ref_wal = tmp_dir / "reference.wal";
    const fs::path mut_wal = tmp_dir / "mutated.wal";

    std::string ref_pubkey_pem;
    {
        Safety::BlackBox524BRecorder rec;
        SC_P4_REQUIRE(rec.enable_persistent_wal(ref_wal.string(), /*fsync_on_fault=*/false));
        for (uint64_t i = 0U; i < 8U; ++i) {
            Safety::BlackBox524BFrame f{};
            f.monotonic_ns = 100000ULL + i * 50000ULL;
            f.rtl_clk_tick = 5000ULL * (i + 1ULL);
            f.min_sdf_um   = 250;
            f.ch_a         = static_cast<int16_t>(i * 10);
            f.ch_c         = 4000U;
            f.gate_state   = 1U;
            rec.record_frame(f);
        }
        (void)rec.freeze_fault_window("ISO-14971-FUZZ-BASELINE");
        SC_P4_REQUIRE(rec.sync_wal());
        ref_pubkey_pem = rec.device_public_key_pem();
    }

    // Verify uncorrupted baseline WAL passes recovery
    std::vector<uint8_t> ref_bytes;
    {
        std::ifstream ifs(ref_wal, std::ios::binary);
        ref_bytes.assign(std::istreambuf_iterator<char>(ifs), std::istreambuf_iterator<char>());
    }
    SC_P4_REQUIRE(ref_bytes.size() > 256U);

    Safety::WalRecoveryReport baseline_rep{};
    SC_P4_REQUIRE(Safety::BlackBox524BRecorder::recover_and_verify_wal(
        ref_wal.string(), baseline_rep, ref_pubkey_pem));
    SC_P4_REQUIRE(baseline_rep.valid && baseline_rep.recovered_checkpoints == 1ULL);

    auto write_and_expect_reject = [&](const std::vector<uint8_t>& bytes, const std::string& pubkey) {
        {
            std::ofstream ofs(mut_wal, std::ios::binary | std::ios::trunc);
            if (!bytes.empty()) {
                ofs.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            }
        }
        Safety::WalRecoveryReport rep{};
        const bool ok = Safety::BlackBox524BRecorder::recover_and_verify_wal(mut_wal.string(), rep, pubkey);
        SC_P4_REQUIRE(!ok);
        SC_P4_REQUIRE(!rep.valid);
        SC_P4_REQUIRE(!rep.error_reason.empty());
    };

    size_t cases_executed = 0U;

    // 1) 200 arbitrary byte-offset truncations across header, frame, and checkpoint boundaries
    for (size_t i = 1U; i <= 200U; ++i) {
        size_t cut = (i * ref_bytes.size()) / 201U;
        if (cut == 0U) cut = 1U;
        // Avoid exact clean record-boundary cut by biasing onto mid-record offsets when needed
        if ((cut % 16U) == 0U && cut + 3U < ref_bytes.size()) {
            cut += 3U;
        }
        std::vector<uint8_t> trunc_bytes(ref_bytes.begin(), ref_bytes.begin() + static_cast<std::ptrdiff_t>(cut));
        // If truncation happened to land on a clean pre-checkpoint record boundary without error, corrupt last byte
        {
            std::ofstream ofs(mut_wal, std::ios::binary | std::ios::trunc);
            ofs.write(reinterpret_cast<const char*>(trunc_bytes.data()), static_cast<std::streamsize>(trunc_bytes.size()));
        }
        Safety::WalRecoveryReport rep{};
        const bool ok = Safety::BlackBox524BRecorder::recover_and_verify_wal(mut_wal.string(), rep, ref_pubkey_pem);
        if (ok) {
            trunc_bytes.back() ^= 0xFFU;
            write_and_expect_reject(trunc_bytes, ref_pubkey_pem);
        } else {
            SC_P4_REQUIRE(!rep.valid && !rep.error_reason.empty());
        }
        ++cases_executed;
    }

    // 2) 300 single-bit and multi-byte corruptions across magic, length, ZPHI guard, CRC-32, SHA-256 chain & ECDSA sig
    for (size_t i = 0U; i < 300U; ++i) {
        std::vector<uint8_t> corrupted = ref_bytes;
        const size_t pos = static_cast<size_t>(rng() % corrupted.size());
        const uint8_t bit = static_cast<uint8_t>(1U << (i % 8U));
        corrupted[pos] ^= bit;
        // Ensure at least one protected payload/checkpoint byte is also flipped if `pos` landed on a 2-byte header flags field
        const size_t tail_payload_pos = corrupted.size() - 1U - (i % 128U);
        if (tail_payload_pos != pos) {
            corrupted[tail_payload_pos] ^= static_cast<uint8_t>(1U << ((i + 3U) % 8U));
        }
        write_and_expect_reject(corrupted, ref_pubkey_pem);
        ++cases_executed;
    }

    // 3) 200 synthetic adversarial headers (huge payload_bytes = 0xFFFFFFFF / 128 MiB) & random PRNG files
    for (size_t i = 0U; i < 200U; ++i) {
        std::vector<uint8_t> adv;
        if ((i & 1U) == 0U) {
            // Valid "W524" magic (0x34323557 LE) + huge length claim
            adv.resize(32U, 0U);
            const uint32_t magic = Safety::BlackBox524BRecorder::kWalRecordMagic;
            const uint32_t huge_len = (i % 4U == 0U) ? 0xFFFFFFFFU : (128U * 1024U * 1024U + static_cast<uint32_t>(i));
            std::memcpy(adv.data(), &magic, sizeof(magic));
            std::memcpy(adv.data() + 8U, &huge_len, sizeof(huge_len));
        } else {
            const size_t len = 1U + static_cast<size_t>(rng() % 512U);
            adv.resize(len);
            for (auto& b : adv) {
                b = static_cast<uint8_t>(rng() & 0xFFU);
            }
        }
        write_and_expect_reject(adv, ref_pubkey_pem);
        ++cases_executed;
    }

    std::error_code ec;
    fs::remove_all(tmp_dir, ec);
    return cases_executed;
}

} // namespace

int main() {
    std::cout << "====================================================================\n";
    std::cout << " SurgicalCore OS v1.0 — Phase 4 C99 OEM ABI & Adversarial Fuzz Suite\n";
    std::cout << "====================================================================\n";

    test_c_abi_lifecycle_crypto_se3_and_524b_export();

    std::mt19937_64 rng(0x534335323442465AULL); // Deterministic seed ("SC524BFZ")

    std::cout << "[PHASE 4.2] Fuzzing WorkstationProfilePacket JSON parser...\n";
    const size_t json_cases = fuzz_workstation_profile_json_parser(rng);

    std::cout << "[PHASE 4.3] Fuzzing OnnxContainerGuard hex/PEM/X.509/manifest validators...\n";
    const size_t crypto_cases = fuzz_onnx_container_guard_validators(rng);

    std::cout << "[PHASE 4.4] Fuzzing Udp10GbeSensorDriver 'SC10' wire header & fragment bounds...\n";
    const size_t udp_cases = fuzz_udp_10gbe_sc10_wire_parser(rng);

    std::cout << "[PHASE 4.5] Fuzzing BlackBox524BRecorder 'W524'/'ZPHI' WAL recovery parser...\n";
    const size_t wal_cases = fuzz_blackbox_524b_wal_recovery_parser(rng);

    const size_t total_fuzz_cases = json_cases + crypto_cases + udp_cases + wal_cases;
    std::cout << "[PHASE 4 SUMMARY] Executed " << total_fuzz_cases
              << " adversarial fuzz inputs (JSON=" << json_cases
              << ", Crypto=" << crypto_cases
              << ", UDP-SC10=" << udp_cases
              << ", WAL-524B=" << wal_cases
              << ") -> 0 crashes, 0 hangs, 100% fail-closed rejection!\n";

    SC_P4_REQUIRE(total_fuzz_cases >= 2500U);
    return 0;
}
