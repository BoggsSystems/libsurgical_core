#pragma once

#include <cstdint>
#include <string>

namespace SurgicalCore::AI {

enum class ExecutionTargetMode : uint8_t {
    VIRTUAL_HIL      = 0,
    PHYSICAL_SILICON = 1
};

struct OnnxContainerManifest {
    std::string onnx_path;
    std::string expected_sha256_hex;
    bool        is_synthetic_benchmark_only{true};
    std::string customer_signoff_id;
    std::string technician_ecdsa_sig_hex;
    std::string technician_pubkey_pem;
};

/**
 * @brief IEC 62304 Class C / FDA 524B Cryptographic ONNX Container & Bright-Line Arming Guard.
 *
 * Enforces:
 *  1. Hard bright-line regulatory lockout preventing synthetic benchmark ONNX models
 *     (`is_synthetic_benchmark_only == true`) from ever arming `PHYSICAL_SILICON`.
 *  2. OpenSSL EVP SHA-256 on-disk integrity verification against `expected_sha256_hex`.
 *  3. OpenSSL EVP ECDSA P-256 signature verification over `{expected_sha256_hex + ":" + customer_signoff_id}`.
 */
class OnnxContainerGuard {
public:
    static inline constexpr const char* kSyntheticSiliconVetoMsg =
        "BRIGHT_LINE_VETO: Synthetic benchmark ONNX model cannot arm PHYSICAL_SILICON";

    [[nodiscard]] static bool validate_for_arming(
        const OnnxContainerManifest& manifest,
        ExecutionTargetMode mode,
        std::string& out_reason);

    [[nodiscard]] static std::string compute_file_sha256_hex(const std::string& file_path);

    [[nodiscard]] static bool generate_ecdsa_p256_keypair_pem(
        std::string& out_privkey_pem,
        std::string& out_pubkey_pem);

    [[nodiscard]] static std::string sign_manifest_ecdsa_p256_hex(
        const std::string& expected_sha256_hex,
        const std::string& customer_signoff_id,
        const std::string& privkey_pem);

    [[nodiscard]] static bool verify_ecdsa_p256_sig_hex(
        const std::string& message,
        const std::string& sig_hex,
        const std::string& pubkey_pem);
};

} // namespace SurgicalCore::AI
