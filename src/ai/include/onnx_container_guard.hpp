#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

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
    std::string technician_cert_pem; // Optional X.509 leaf certificate signed by an enrolled Root-CA
};

struct OnnxArmingValidationResult {
    bool                                        allowed{false};
    std::string                                 reason;
    std::string                                 computed_sha256_hex;
    std::shared_ptr<const std::vector<uint8_t>> verified_model_bytes;
};

/**
 * @brief IEC 62304 Class C / FDA 524B Cryptographic ONNX Container & Bright-Line Arming Guard.
 *
 * Enforces:
 *  1. Hard bright-line regulatory lockout preventing synthetic benchmark ONNX models
 *     (`is_synthetic_benchmark_only == true`) from ever arming `PHYSICAL_SILICON`.
 *  2. Atomic single-read in-memory TOCTOU elimination (`verified_model_bytes`) with OpenSSL EVP SHA-256.
 *  3. Mandatory non-empty ECDSA P-256 signature verification in `PHYSICAL_SILICON` mode.
 *  4. Pinned Trusted Authority / Root-CA Key Ring & OpenSSL `X509_verify` certificate chain validation.
 */
class OnnxContainerGuard {
public:
    static inline constexpr const char* kSyntheticSiliconVetoMsg =
        "BRIGHT_LINE_VETO: Synthetic benchmark ONNX model cannot arm PHYSICAL_SILICON";

    [[nodiscard]] static bool validate_for_arming(
        const OnnxContainerManifest& manifest,
        ExecutionTargetMode mode,
        std::string& out_reason);

    /// Atomically reads `.onnx` bytes into memory once, verifies SHA-256, ECDSA P-256 & Root-CA pinning,
    /// and returns immutable `verified_model_bytes` for zero-TOCTOU `Ort::Session` memory initialization.
    [[nodiscard]] static OnnxArmingValidationResult validate_and_load_for_arming(
        const OnnxContainerManifest& manifest,
        ExecutionTargetMode mode);

    [[nodiscard]] static std::string compute_buffer_sha256_hex(const uint8_t* data, size_t size);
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

    // Pinned Trusted Authority / Root-CA Key Ring Management
    static bool enroll_trusted_signer_pubkey_pem(const std::string& pubkey_or_cert_pem);
    static void set_require_pinned_authority(bool required) noexcept;
    [[nodiscard]] static bool require_pinned_authority() noexcept;
    static void clear_trusted_authorities() noexcept;
    [[nodiscard]] static size_t trusted_authority_count() noexcept;

    /// Verifies an X.509 certificate's cryptographic signature against a Root-CA public key or CA X.509 PEM
    /// via OpenSSL `X509_verify`, optionally extracting the leaf certificate's public key PEM.
    [[nodiscard]] static bool verify_x509_cert_signed_by_authority(
        const std::string& leaf_cert_pem,
        const std::string& authority_pubkey_or_cert_pem,
        std::string* out_leaf_pubkey_pem = nullptr);

    /// Issues an OpenSSL X.509v3 ECDSA-SHA256 certificate (Root-CA or CA-signed technician leaf certificate).
    [[nodiscard]] static bool issue_x509_cert_p256_pem(
        const std::string& subject_common_name,
        const std::string& subject_pubkey_pem,
        const std::string& issuer_common_name,
        const std::string& issuer_privkey_pem,
        bool is_ca,
        std::string& out_cert_pem);
};

} // namespace SurgicalCore::AI
