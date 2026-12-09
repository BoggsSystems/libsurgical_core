#include "blackbox_524b_recorder.hpp"
#include "pkcs11_hardware_keystore.hpp"

#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <openssl/bio.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/x509.h>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

#define SC_P11_REQUIRE(cond)                                                                        \
    do {                                                                                            \
        if (!(cond)) {                                                                              \
            std::cerr << "[PKCS11 TEST FAILED] " #cond " at " << __FILE__ << ":" << __LINE__ << "\n"; \
            std::exit(1);                                                                           \
        }                                                                                           \
    } while (false)

namespace {

std::vector<uint8_t> hex_to_bytes(const std::string& hex) {
    SC_P11_REQUIRE(hex.size() % 2 == 0);
    std::vector<uint8_t> out(hex.size() / 2);
    for (size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<uint8_t>(std::stoul(hex.substr(i * 2, 2), nullptr, 16));
    }
    return out;
}

bool verify_der_sig_with_spki(
    const std::string& spki_pem,
    const std::string& payload,
    const std::vector<uint8_t>& der_sig)
{
    BIO* bio = BIO_new_mem_buf(spki_pem.data(), static_cast<int>(spki_pem.size()));
    if (!bio) return false;
    EVP_PKEY* pkey = PEM_read_bio_PUBKEY(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    if (!pkey) return false;

    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    const bool ok = ctx &&
        (EVP_DigestVerifyInit(ctx, nullptr, EVP_sha256(), nullptr, pkey) == 1) &&
        (EVP_DigestVerifyUpdate(ctx, payload.data(), payload.size()) == 1) &&
        (EVP_DigestVerifyFinal(ctx, der_sig.data(), der_sig.size()) == 1);
    EVP_MD_CTX_free(ctx);
    EVP_PKEY_free(pkey);
    return ok;
}

bool run_softhsm2_init_token(
    const std::string& util_path,
    const std::string& label,
    const std::string& so_pin,
    const std::string& user_pin)
{
    pid_t pid = ::fork();
    if (pid == 0) {
        const char* argv[] = {
            util_path.c_str(),
            "--init-token",
            "--free",
            "--label", label.c_str(),
            "--so-pin", so_pin.c_str(),
            "--pin", user_pin.c_str(),
            nullptr
        };
        ::execv(util_path.c_str(), const_cast<char* const*>(argv));
        _exit(127);
    }
    int status = 0;
    if (::waitpid(pid, &status, 0) < 0) {
        return false;
    }
    return WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

} // namespace

int main() {
    std::cout << "[TEST] Pkcs11HardwareKeyStore + SoftHSM2 + BlackBox524BRecorder E2E...\n";

    const std::string module_path = SurgicalCore::Security::Pkcs11HardwareKeyStore::resolve_module_path();
    SC_P11_REQUIRE(!module_path.empty());
    std::cout << "  Resolved PKCS#11 module: " << module_path << "\n";

    std::string softhsm2_util;
    for (const char* cand : {"/opt/homebrew/bin/softhsm2-util", "/usr/bin/softhsm2-util", "/usr/local/bin/softhsm2-util"}) {
        if (std::filesystem::exists(cand)) {
            softhsm2_util = cand;
            break;
        }
    }
    SC_P11_REQUIRE(!softhsm2_util.empty());

    // Create isolated ephemeral SoftHSM2 token directory
    const auto temp_dir = std::filesystem::temp_directory_path() /
        ("sc200_softhsm2_test_" + std::to_string(::getpid()));
    const auto token_dir = temp_dir / "tokens";
    std::error_code ec;
    std::filesystem::remove_all(temp_dir, ec);
    std::filesystem::create_directories(token_dir);

    const auto conf_path = temp_dir / "softhsm2.conf";
    {
        std::ofstream conf(conf_path);
        conf << "directories.tokendir = " << token_dir.string() << "\n"
             << "objectstore.backend = file\n"
             << "log.level = ERROR\n";
    }
    ::setenv("SOFTHSM2_CONF", conf_path.c_str(), 1);

    const std::string token_label = "sc200-test-tok";
    const std::string user_pin = "654321";
    SC_P11_REQUIRE(run_softhsm2_init_token(softhsm2_util, token_label, "123456", user_pin));

    SurgicalCore::Security::Pkcs11KeyStoreConfig cfg{};
    cfg.module_path = module_path;
    cfg.token_label = token_label;
    cfg.user_pin = user_pin;
    cfg.finalize_on_destroy = true;

    auto keystore = std::make_shared<SurgicalCore::Security::Pkcs11HardwareKeyStore>(cfg);
    std::string err;
    SC_P11_REQUIRE(keystore->initialize(err));
    SC_P11_REQUIRE(keystore->is_initialized());
    const auto st = keystore->status();
    SC_P11_REQUIRE(st.token_label == token_label);

    // 1. Generate non-extractable ECDSA P-256 keypair inside SoftHSM2
    const std::string bb_label = "sc200-blackbox-524b";
    SurgicalCore::Security::KeyMetadata meta{};
    SC_P11_REQUIRE(keystore->ensure_ecdsa_p256_key(bb_label, meta, err));
    SC_P11_REQUIRE(meta.sensitive);
    SC_P11_REQUIRE(meta.non_extractable);
    SC_P11_REQUIRE(meta.public_key_spki_pem.find("BEGIN PUBLIC KEY") != std::string::npos);
    SC_P11_REQUIRE(keystore->verify_private_key_non_extractable(bb_label));

    // 2. Verify ASN.1 DER ECDSA_SIG signing + OpenSSL verification
    const std::string sample_payload = "SC200_FDA_524B_CHAIN_HASH_TEST_PAYLOAD";
    std::vector<uint8_t> der_sig;
    SC_P11_REQUIRE(keystore->sign_payload_ecdsa_p256_der(bb_label, sample_payload, der_sig, err));
    SC_P11_REQUIRE(der_sig.size() >= 68 && der_sig[0] == 0x30); // ASN.1 SEQUENCE
    SC_P11_REQUIRE(verify_der_sig_with_spki(meta.public_key_spki_pem, sample_payload, der_sig));

    // 3. Verify :8443 mTLS CSR generation + X509_REQ_verify + TLS 1.3 CertificateVerify signing
    const std::string mtls_label = "sc200-mtls-8443";
    SurgicalCore::Security::KeyMetadata mtls_meta{};
    SC_P11_REQUIRE(keystore->ensure_ecdsa_p256_key(mtls_label, mtls_meta, err));
    std::string csr_pem;
    SC_P11_REQUIRE(keystore->generate_csr_pem(
        mtls_label,
        "SC200-2026-0042",
        {"DNS:SC200-2026-0042.sc200.local", "DNS:localhost", "IP:127.0.0.1"},
        csr_pem,
        err));
    SC_P11_REQUIRE(csr_pem.find("BEGIN CERTIFICATE REQUEST") != std::string::npos);

    BIO* csr_bio = BIO_new_mem_buf(csr_pem.data(), static_cast<int>(csr_pem.size()));
    X509_REQ* req = PEM_read_bio_X509_REQ(csr_bio, nullptr, nullptr, nullptr);
    BIO_free(csr_bio);
    SC_P11_REQUIRE(req != nullptr);
    EVP_PKEY* req_pub = X509_REQ_get0_pubkey(req);
    SC_P11_REQUIRE(req_pub != nullptr);
    SC_P11_REQUIRE(X509_REQ_verify(req, req_pub) == 1);
    X509_REQ_free(req);

    std::array<uint8_t, 32> transcript_hash{};
    for (size_t i = 0; i < transcript_hash.size(); ++i) {
        transcript_hash[i] = static_cast<uint8_t>(0xA5U ^ i);
    }
    std::vector<uint8_t> cv_sig;
    SC_P11_REQUIRE(keystore->sign_tls13_certificate_verify(
        mtls_label, transcript_hash.data(), transcript_hash.size(), cv_sig, err));
    std::string cv_input;
    cv_input.append(64, ' ');
    cv_input.append("TLS 1.3, client CertificateVerify");
    cv_input.push_back('\0');
    cv_input.append(reinterpret_cast<const char*>(transcript_hash.data()), transcript_hash.size());
    SC_P11_REQUIRE(verify_der_sig_with_spki(mtls_meta.public_key_spki_pem, cv_input, cv_sig));

    // 4. End-to-End BlackBox524BRecorder integration with SoftHSM2 token & persistent WAL
    const auto wal_path = temp_dir / "blackbox_524b_softhsm2.wal";
    {
        SurgicalCore::Safety::BlackBox524BRecorder recorder;
        SC_P11_REQUIRE(recorder.set_hardware_keystore(keystore, bb_label));
        SC_P11_REQUIRE(recorder.has_hardware_keystore());
        SC_P11_REQUIRE(recorder.device_public_key_pem() == meta.public_key_spki_pem);
        SC_P11_REQUIRE(recorder.enable_persistent_wal(wal_path.string(), true));

        for (uint32_t i = 0; i < 16; ++i) {
            SurgicalCore::Safety::BlackBox524BFrame f{};
            f.monotonic_ns = 1'000'000ULL + i * 50'000ULL;
            f.rtl_clk_tick = 100ULL + i * 5'000ULL;
            f.bar0_status_flags = (i == 15) ? 0x0U : 0x7U;
            f.bar0_interlock_cause = (i == 15) ? 8U : 0U; // SAF-01 SDF floor breach
            f.min_sdf_um = (i == 15) ? 110 : 950;
            f.phy_id = 0;
            f.gate_state = (i == 15) ? 0 : 2;
            f.fault_clk_delta = (i == 15) ? 1 : 0;
            recorder.record_frame(f);
        }

        const auto entry = recorder.freeze_fault_window("ISO14971-HAZ-SAF01-SDF-FLOOR");
        SC_P11_REQUIRE(!entry.ecdsa_p256_sig_hex.empty());
        SC_P11_REQUIRE(SurgicalCore::Safety::BlackBox524BRecorder::verify_ecdsa_p256_hex(
            entry.chain_hash_sha256,
            entry.ecdsa_p256_sig_hex,
            meta.public_key_spki_pem));
        SC_P11_REQUIRE(recorder.verify_ledger_integrity());

        const std::string vv_cert = recorder.synthesize_vv_certificate_json();
        SC_P11_REQUIRE(vv_cert.find("\"ledger_integrity_verified\":true") != std::string::npos);

        // Also cross-check signature bytes directly
        const auto sig_bytes = hex_to_bytes(entry.ecdsa_p256_sig_hex);
        SC_P11_REQUIRE(verify_der_sig_with_spki(meta.public_key_spki_pem, entry.chain_hash_sha256, sig_bytes));
    }

    // 5. Recover & cryptographically verify the WAL independently using the SoftHSM2 SPKI public key
    SurgicalCore::Safety::WalRecoveryReport recovery{};
    SC_P11_REQUIRE(SurgicalCore::Safety::BlackBox524BRecorder::recover_and_verify_wal(
        wal_path.string(), recovery, meta.public_key_spki_pem));
    SC_P11_REQUIRE(recovery.valid);
    SC_P11_REQUIRE(recovery.recovered_frames == 16);
    SC_P11_REQUIRE(recovery.recovered_checkpoints == 1);

    keystore->shutdown();
    std::filesystem::remove_all(temp_dir, ec);
    std::cout << "[PASS] Pkcs11HardwareKeyStore + SoftHSM2 + BlackBox524BRecorder verified.\n";
    return 0;
}
