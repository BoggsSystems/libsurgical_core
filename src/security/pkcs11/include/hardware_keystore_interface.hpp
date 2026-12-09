#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace SurgicalCore::Security {

/**
 * @brief Runtime status of the hardware-backed or SoftHSM2 PKCS#11 KeyStore.
 */
struct KeyStoreStatus {
    bool        initialized{false};
    bool        hardware_backed{false}; // true for Orin OP-TEE libckteec.so.0, false for SoftHSM2
    std::string module_path;
    std::string token_label;
    std::string manufacturer_id;
};

/**
 * @brief Non-extractable ECDSA P-256 keypair metadata stored inside PKCS#11 token.
 */
struct KeyMetadata {
    std::string key_label;
    std::string key_id_hex;
    bool        sensitive{true};        // CKA_SENSITIVE=TRUE
    bool        non_extractable{true};  // CKA_EXTRACTABLE=FALSE
    std::string public_key_spki_pem;
};

/**
 * @brief Abstract Hardware KeyStore Interface (OP-TEE PKCS#11 on SC-200 Orin NX / SoftHSM2 on CI).
 *
 * Enforces non-extractable private keys (`CKA_SENSITIVE=TRUE`, `CKA_EXTRACTABLE=FALSE`),
 * raw digest ECDSA P-256 signing returning OpenSSL-compatible ASN.1 DER `ECDSA_SIG`,
 * SPKI public key export, and `:8443` mTLS CSR / TLS 1.3 CertificateVerify operations.
 */
class IHardwareKeyStore {
public:
    virtual ~IHardwareKeyStore() = default;

    [[nodiscard]] virtual bool is_initialized() const noexcept = 0;
    [[nodiscard]] virtual KeyStoreStatus status() const = 0;

    /// Ensures a non-extractable ECDSA P-256 keypair with `key_label` exists on the token (creating if absent).
    virtual bool ensure_ecdsa_p256_key(
        const std::string& key_label,
        KeyMetadata& out_meta,
        std::string& out_error) = 0;

    /// Looks up an existing ECDSA P-256 keypair with `key_label` on the token.
    virtual bool find_ecdsa_p256_key(
        const std::string& key_label,
        KeyMetadata& out_meta,
        std::string& out_error) const = 0;

    /// Exports the SubjectPublicKeyInfo (`-----BEGIN PUBLIC KEY-----`) PEM for `key_label`.
    virtual bool export_public_key_spki_pem(
        const std::string& key_label,
        std::string& out_spki_pem,
        std::string& out_error) const = 0;

    /// Signs a pre-hashed 32-byte SHA-256 digest via `CKM_ECDSA`, returning ASN.1 DER `ECDSA_SIG`.
    virtual bool sign_sha256_digest_der(
        const std::string& key_label,
        const uint8_t* digest32,
        size_t digest_len,
        std::vector<uint8_t>& out_der_sig,
        std::string& out_error) const = 0;

    /// Hashes `payload` with SHA-256 and signs via `sign_sha256_digest_der`, returning ASN.1 DER `ECDSA_SIG`.
    virtual bool sign_payload_ecdsa_p256_der(
        const std::string& key_label,
        const std::string& payload,
        std::vector<uint8_t>& out_der_sig,
        std::string& out_error) const = 0;

    /// Generates an X.509v3 PKCS#10 CSR signed in-token (`CKM_ECDSA`) for `:8443` mTLS provisioning.
    virtual bool generate_csr_pem(
        const std::string& key_label,
        const std::string& common_name,
        const std::vector<std::string>& subject_alt_names,
        std::string& out_csr_pem,
        std::string& out_error) const = 0;

    /// Signs a TLS 1.3 CertificateVerify 32-byte transcript hash using the in-token `:8443` mTLS key.
    virtual bool sign_tls13_certificate_verify(
        const std::string& key_label,
        const uint8_t* transcript_hash32,
        size_t hash_len,
        std::vector<uint8_t>& out_der_sig,
        std::string& out_error) const = 0;
};

} // namespace SurgicalCore::Security
