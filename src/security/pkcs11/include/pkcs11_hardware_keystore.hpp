#pragma once

#include "hardware_keystore_interface.hpp"

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace SurgicalCore::Security {

struct Pkcs11KeyStoreConfig {
    /// Explicit PKCS#11 shared library path (empty = auto-search SoftHSM2 & OP-TEE libckteec.so.0)
    std::string module_path;
    std::string token_label{"sc200-appliance"};
    std::string user_pin;
    bool        finalize_on_destroy{false};
};

/**
 * @brief Dynamic `dlopen` + OASIS PKCS#11 (`C_GetFunctionList`) Hardware KeyStore.
 *
 * Auto-discovers:
 *  1. `$SURGICAL_PKCS11_MODULE` (if set)
 *  2. `/opt/homebrew/opt/softhsm/lib/softhsm/libsofthsm2.so`
 *  3. `/usr/lib/softhsm/libsofthsm2.so`
 *  4. `/usr/lib/aarch64-linux-gnu/softhsm/libsofthsm2.so`
 *  5. `/usr/lib/aarch64-linux-gnu/libckteec.so.0` (Orin OP-TEE PKCS#11 TA)
 *  6. `/usr/lib/libckteec.so.0`
 */
class Pkcs11HardwareKeyStore final : public IHardwareKeyStore {
public:
    explicit Pkcs11HardwareKeyStore(Pkcs11KeyStoreConfig config = {});
    ~Pkcs11HardwareKeyStore() override;

    Pkcs11HardwareKeyStore(const Pkcs11HardwareKeyStore&) = delete;
    Pkcs11HardwareKeyStore& operator=(const Pkcs11HardwareKeyStore&) = delete;

    [[nodiscard]] static std::vector<std::string> candidate_module_paths(const std::string& explicit_path = {});
    [[nodiscard]] static std::string resolve_module_path(const std::string& explicit_path = {});

    bool initialize(std::string& out_error);
    void shutdown() noexcept;

    [[nodiscard]] bool is_initialized() const noexcept override;
    [[nodiscard]] KeyStoreStatus status() const override;

    bool ensure_ecdsa_p256_key(
        const std::string& key_label,
        KeyMetadata& out_meta,
        std::string& out_error) override;

    bool find_ecdsa_p256_key(
        const std::string& key_label,
        KeyMetadata& out_meta,
        std::string& out_error) const override;

    bool export_public_key_spki_pem(
        const std::string& key_label,
        std::string& out_spki_pem,
        std::string& out_error) const override;

    bool sign_sha256_digest_der(
        const std::string& key_label,
        const uint8_t* digest32,
        size_t digest_len,
        std::vector<uint8_t>& out_der_sig,
        std::string& out_error) const override;

    bool sign_payload_ecdsa_p256_der(
        const std::string& key_label,
        const std::string& payload,
        std::vector<uint8_t>& out_der_sig,
        std::string& out_error) const override;

    bool generate_csr_pem(
        const std::string& key_label,
        const std::string& common_name,
        const std::vector<std::string>& subject_alt_names,
        std::string& out_csr_pem,
        std::string& out_error) const override;

    bool sign_tls13_certificate_verify(
        const std::string& key_label,
        const uint8_t* transcript_hash32,
        size_t hash_len,
        std::vector<uint8_t>& out_der_sig,
        std::string& out_error) const override;

    /// Verifies that raw private key value (`CKA_VALUE`) cannot be extracted from the token.
    [[nodiscard]] bool verify_private_key_non_extractable(const std::string& key_label) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    mutable std::mutex mutex_;
};

} // namespace SurgicalCore::Security
