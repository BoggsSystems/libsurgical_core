#include "onnx_container_guard.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <openssl/asn1.h>
#include <openssl/bio.h>
#include <openssl/ec.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>
#include <sstream>
#include <vector>

namespace SurgicalCore::AI {

namespace {

struct TrustedAuthorityRegistry {
    std::mutex               mtx;
    std::atomic<bool>        require_pinned{false};
    std::vector<std::string> entries; // Canonical PUBLIC KEY PEM or X.509 CA Cert PEM
};

TrustedAuthorityRegistry& authority_registry() {
    static TrustedAuthorityRegistry reg;
    return reg;
}

EVP_PKEY* parse_pubkey_or_cert_pem(const std::string& pem, X509** out_x509 = nullptr) {
    if (out_x509) {
        *out_x509 = nullptr;
    }
    if (pem.empty()) {
        return nullptr;
    }
    if (pem.find("BEGIN CERTIFICATE") != std::string::npos) {
        BIO* cbio = BIO_new_mem_buf(pem.data(), static_cast<int>(pem.size()));
        if (!cbio) {
            return nullptr;
        }
        X509* cert = PEM_read_bio_X509(cbio, nullptr, nullptr, nullptr);
        BIO_free(cbio);
        if (!cert) {
            return nullptr;
        }
        EVP_PKEY* pkey = X509_get_pubkey(cert);
        if (out_x509) {
            *out_x509 = cert;
        } else {
            X509_free(cert);
        }
        return pkey;
    }

    BIO* bio = BIO_new_mem_buf(pem.data(), static_cast<int>(pem.size()));
    if (!bio) {
        return nullptr;
    }
    EVP_PKEY* pkey = PEM_read_bio_PUBKEY(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    return pkey;
}

std::string evp_pubkey_to_pem(EVP_PKEY* pkey) {
    if (!pkey) {
        return {};
    }
    BIO* bio = BIO_new(BIO_s_mem());
    if (!bio) {
        return {};
    }
    std::string out;
    if (PEM_write_bio_PUBKEY(bio, pkey) == 1) {
        char* ptr = nullptr;
        const long len = BIO_get_mem_data(bio, &ptr);
        if (len > 0 && ptr) {
            out.assign(ptr, static_cast<size_t>(len));
        }
    }
    BIO_free(bio);
    return out;
}

bool pubkeys_equal_pem(const std::string& pem_a, const std::string& pem_b) {
    EVP_PKEY* ka = parse_pubkey_or_cert_pem(pem_a);
    EVP_PKEY* kb = parse_pubkey_or_cert_pem(pem_b);
    const bool eq = (ka != nullptr && kb != nullptr && EVP_PKEY_eq(ka, kb) == 1);
    if (ka) EVP_PKEY_free(ka);
    if (kb) EVP_PKEY_free(kb);
    return eq;
}

bool read_file_atomic_bytes(const std::string& file_path, std::vector<uint8_t>& out_bytes) {
    out_bytes.clear();
    if (file_path.empty()) {
        return false;
    }
    std::ifstream ifs(file_path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        return false;
    }
    const std::streamsize end_pos = ifs.tellg();
    if (end_pos <= 0) {
        return false;
    }
    ifs.seekg(0, std::ios::beg);
    out_bytes.resize(static_cast<size_t>(end_pos));
    if (!ifs.read(reinterpret_cast<char*>(out_bytes.data()), end_pos) || ifs.gcount() != end_pos) {
        out_bytes.clear();
        return false;
    }
    return true;
}

std::string to_lower_hex(const std::string& s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return out;
}

std::string bytes_to_hex(const unsigned char* data, size_t len) {
    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (size_t i = 0; i < len; ++i) {
        oss << std::setw(2) << static_cast<unsigned int>(data[i]);
    }
    return oss.str();
}

bool hex_to_bytes(const std::string& hex, std::vector<unsigned char>& out) {
    if (hex.empty() || (hex.size() & 1U) != 0U) {
        return false;
    }
    out.clear();
    out.reserve(hex.size() / 2U);
    auto hex_nibble = [](unsigned char c, unsigned char& v) -> bool {
        if (c >= '0' && c <= '9') { v = static_cast<unsigned char>(c - '0'); return true; }
        if (c >= 'a' && c <= 'f') { v = static_cast<unsigned char>(10 + (c - 'a')); return true; }
        if (c >= 'A' && c <= 'F') { v = static_cast<unsigned char>(10 + (c - 'A')); return true; }
        return false;
    };
    for (size_t i = 0; i < hex.size(); i += 2U) {
        unsigned char hi = 0;
        unsigned char lo = 0;
        if (!hex_nibble(static_cast<unsigned char>(hex[i]), hi) ||
            !hex_nibble(static_cast<unsigned char>(hex[i + 1U]), lo)) {
            return false;
        }
        out.push_back(static_cast<unsigned char>((hi << 4U) | lo));
    }
    return true;
}

} // namespace

std::string OnnxContainerGuard::compute_buffer_sha256_hex(const uint8_t* data, size_t size) {
    if (!data || size == 0U) {
        return {};
    }
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        return {};
    }
    unsigned char digest[EVP_MAX_MD_SIZE]{};
    unsigned int digest_len = 0;
    const bool ok =
        (EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr) == 1) &&
        (EVP_DigestUpdate(ctx, data, size) == 1) &&
        (EVP_DigestFinal_ex(ctx, digest, &digest_len) == 1);
    EVP_MD_CTX_free(ctx);
    return ok ? bytes_to_hex(digest, digest_len) : std::string{};
}

std::string OnnxContainerGuard::compute_file_sha256_hex(const std::string& file_path) {
    std::vector<uint8_t> bytes;
    if (!read_file_atomic_bytes(file_path, bytes)) {
        return {};
    }
    return compute_buffer_sha256_hex(bytes.data(), bytes.size());
}

bool OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(
    std::string& out_privkey_pem,
    std::string& out_pubkey_pem)
{
    EVP_PKEY* pkey = EVP_EC_gen("P-256");
    if (!pkey) {
        return false;
    }

    BIO* priv_bio = BIO_new(BIO_s_mem());
    BIO* pub_bio = BIO_new(BIO_s_mem());
    if (!priv_bio || !pub_bio) {
        if (priv_bio) BIO_free(priv_bio);
        if (pub_bio) BIO_free(pub_bio);
        EVP_PKEY_free(pkey);
        return false;
    }

    const bool wrote_ok =
        (PEM_write_bio_PrivateKey(priv_bio, pkey, nullptr, nullptr, 0, nullptr, nullptr) == 1) &&
        (PEM_write_bio_PUBKEY(pub_bio, pkey) == 1);

    if (!wrote_ok) {
        BIO_free(priv_bio);
        BIO_free(pub_bio);
        EVP_PKEY_free(pkey);
        return false;
    }

    char* priv_ptr = nullptr;
    const long priv_len = BIO_get_mem_data(priv_bio, &priv_ptr);
    char* pub_ptr = nullptr;
    const long pub_len = BIO_get_mem_data(pub_bio, &pub_ptr);

    if (priv_len > 0 && pub_len > 0 && priv_ptr && pub_ptr) {
        out_privkey_pem.assign(priv_ptr, static_cast<size_t>(priv_len));
        out_pubkey_pem.assign(pub_ptr, static_cast<size_t>(pub_len));
    }

    BIO_free(priv_bio);
    BIO_free(pub_bio);
    EVP_PKEY_free(pkey);
    return !out_privkey_pem.empty() && !out_pubkey_pem.empty();
}

std::string OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
    const std::string& expected_sha256_hex,
    const std::string& customer_signoff_id,
    const std::string& privkey_pem)
{
    if (privkey_pem.empty()) {
        return {};
    }
    BIO* bio = BIO_new_mem_buf(privkey_pem.data(), static_cast<int>(privkey_pem.size()));
    if (!bio) {
        return {};
    }
    EVP_PKEY* pkey = PEM_read_bio_PrivateKey(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    if (!pkey) {
        return {};
    }

    const std::string payload = expected_sha256_hex + ":" + customer_signoff_id;
    EVP_MD_CTX* mctx = EVP_MD_CTX_new();
    if (!mctx) {
        EVP_PKEY_free(pkey);
        return {};
    }

    size_t sig_len = 0;
    std::vector<unsigned char> sig;
    bool ok = (EVP_DigestSignInit(mctx, nullptr, EVP_sha256(), nullptr, pkey) == 1) &&
              (EVP_DigestSignUpdate(mctx, payload.data(), payload.size()) == 1) &&
              (EVP_DigestSignFinal(mctx, nullptr, &sig_len) == 1) &&
              (sig_len > 0);
    if (ok) {
        sig.resize(sig_len);
        ok = (EVP_DigestSignFinal(mctx, sig.data(), &sig_len) == 1);
    }

    EVP_MD_CTX_free(mctx);
    EVP_PKEY_free(pkey);
    if (!ok) {
        return {};
    }
    return bytes_to_hex(sig.data(), sig_len);
}

bool OnnxContainerGuard::verify_ecdsa_p256_sig_hex(
    const std::string& message,
    const std::string& sig_hex,
    const std::string& pubkey_pem)
{
    std::vector<unsigned char> sig_bytes;
    if (pubkey_pem.empty() || !hex_to_bytes(sig_hex, sig_bytes)) {
        return false;
    }

    BIO* bio = BIO_new_mem_buf(pubkey_pem.data(), static_cast<int>(pubkey_pem.size()));
    if (!bio) {
        return false;
    }
    EVP_PKEY* pkey = PEM_read_bio_PUBKEY(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    if (!pkey) {
        return false;
    }

    EVP_MD_CTX* mctx = EVP_MD_CTX_new();
    if (!mctx) {
        EVP_PKEY_free(pkey);
        return false;
    }

    const bool verified =
        (EVP_DigestVerifyInit(mctx, nullptr, EVP_sha256(), nullptr, pkey) == 1) &&
        (EVP_DigestVerifyUpdate(mctx, message.data(), message.size()) == 1) &&
        (EVP_DigestVerifyFinal(mctx, sig_bytes.data(), sig_bytes.size()) == 1);

    EVP_MD_CTX_free(mctx);
    EVP_PKEY_free(pkey);
    return verified;
}

bool OnnxContainerGuard::enroll_trusted_signer_pubkey_pem(const std::string& pubkey_or_cert_pem) {
    EVP_PKEY* pkey = parse_pubkey_or_cert_pem(pubkey_or_cert_pem);
    if (!pkey) {
        return false;
    }
    EVP_PKEY_free(pkey);

    auto& reg = authority_registry();
    std::lock_guard<std::mutex> lock(reg.mtx);
    for (const auto& existing : reg.entries) {
        if (existing == pubkey_or_cert_pem ||
            (existing.find("BEGIN PUBLIC KEY") != std::string::npos &&
             pubkey_or_cert_pem.find("BEGIN PUBLIC KEY") != std::string::npos &&
             pubkeys_equal_pem(existing, pubkey_or_cert_pem))) {
            return true;
        }
    }
    reg.entries.push_back(pubkey_or_cert_pem);
    return true;
}

void OnnxContainerGuard::set_require_pinned_authority(bool required) noexcept {
    authority_registry().require_pinned.store(required, std::memory_order_release);
}

bool OnnxContainerGuard::require_pinned_authority() noexcept {
    return authority_registry().require_pinned.load(std::memory_order_acquire);
}

void OnnxContainerGuard::clear_trusted_authorities() noexcept {
    auto& reg = authority_registry();
    std::lock_guard<std::mutex> lock(reg.mtx);
    reg.entries.clear();
    reg.require_pinned.store(false, std::memory_order_release);
}

size_t OnnxContainerGuard::trusted_authority_count() noexcept {
    auto& reg = authority_registry();
    std::lock_guard<std::mutex> lock(reg.mtx);
    return reg.entries.size();
}

bool OnnxContainerGuard::verify_x509_cert_signed_by_authority(
    const std::string& leaf_cert_pem,
    const std::string& authority_pubkey_or_cert_pem,
    std::string* out_leaf_pubkey_pem)
{
    if (out_leaf_pubkey_pem) {
        out_leaf_pubkey_pem->clear();
    }
    if (leaf_cert_pem.empty() || authority_pubkey_or_cert_pem.empty()) {
        return false;
    }

    BIO* lbio = BIO_new_mem_buf(leaf_cert_pem.data(), static_cast<int>(leaf_cert_pem.size()));
    if (!lbio) {
        return false;
    }
    X509* leaf = PEM_read_bio_X509(lbio, nullptr, nullptr, nullptr);
    BIO_free(lbio);
    if (!leaf) {
        return false;
    }

    X509* ca_cert = nullptr;
    EVP_PKEY* auth_pkey = parse_pubkey_or_cert_pem(authority_pubkey_or_cert_pem, &ca_cert);
    if (!auth_pkey) {
        X509_free(leaf);
        return false;
    }

    bool valid = true;
    if (ca_cert != nullptr) {
        if (X509_NAME_cmp(X509_get_issuer_name(leaf), X509_get_subject_name(ca_cert)) != 0) {
            valid = false;
        }
        // Verify CA certificate has CA basic constraint if present
        const int ca_flag = X509_check_ca(ca_cert);
        if (ca_flag == 0) {
            valid = false;
        }
        X509_free(ca_cert);
    }

    if (valid) {
        ASN1_TIME* now_asn1 = ASN1_TIME_set(nullptr, std::time(nullptr));
        if (!now_asn1) {
            valid = false;
        } else {
            if (ASN1_TIME_compare(X509_get0_notBefore(leaf), now_asn1) > 0 ||
                ASN1_TIME_compare(X509_get0_notAfter(leaf), now_asn1) < 0) {
                valid = false;
            }
            ASN1_TIME_free(now_asn1);
        }
    }

    if (valid) {
        valid = (X509_verify(leaf, auth_pkey) == 1);
    }

    if (valid && out_leaf_pubkey_pem != nullptr) {
        EVP_PKEY* leaf_pkey = X509_get_pubkey(leaf);
        if (leaf_pkey) {
            *out_leaf_pubkey_pem = evp_pubkey_to_pem(leaf_pkey);
            EVP_PKEY_free(leaf_pkey);
            if (out_leaf_pubkey_pem->empty()) {
                valid = false;
            }
        } else {
            valid = false;
        }
    }

    EVP_PKEY_free(auth_pkey);
    X509_free(leaf);
    return valid;
}

bool OnnxContainerGuard::issue_x509_cert_p256_pem(
    const std::string& subject_common_name,
    const std::string& subject_pubkey_pem,
    const std::string& issuer_common_name,
    const std::string& issuer_privkey_pem,
    bool is_ca,
    std::string& out_cert_pem)
{
    out_cert_pem.clear();
    if (subject_common_name.empty() || subject_pubkey_pem.empty() ||
        issuer_common_name.empty() || issuer_privkey_pem.empty()) {
        return false;
    }

    EVP_PKEY* subj_pkey = parse_pubkey_or_cert_pem(subject_pubkey_pem);
    if (!subj_pkey) {
        return false;
    }

    BIO* ibio = BIO_new_mem_buf(issuer_privkey_pem.data(), static_cast<int>(issuer_privkey_pem.size()));
    if (!ibio) {
        EVP_PKEY_free(subj_pkey);
        return false;
    }
    EVP_PKEY* issuer_pkey = PEM_read_bio_PrivateKey(ibio, nullptr, nullptr, nullptr);
    BIO_free(ibio);
    if (!issuer_pkey) {
        EVP_PKEY_free(subj_pkey);
        return false;
    }

    X509* cert = X509_new();
    if (!cert) {
        EVP_PKEY_free(issuer_pkey);
        EVP_PKEY_free(subj_pkey);
        return false;
    }

    bool ok = (X509_set_version(cert, 2L) == 1) &&
              (ASN1_INTEGER_set(X509_get_serialNumber(cert), is_ca ? 1001L : 2002L) == 1) &&
              (X509_gmtime_adj(X509_getm_notBefore(cert), -300L) != nullptr) &&
              (X509_gmtime_adj(X509_getm_notAfter(cert), 31536000L * 5L) != nullptr) &&
              (X509_set_pubkey(cert, subj_pkey) == 1);

    if (ok) {
        X509_NAME* subj_name = X509_NAME_new();
        if (!subj_name) {
            ok = false;
        } else {
            ok = (X509_NAME_add_entry_by_txt(
                      subj_name, "CN", MBSTRING_ASC,
                      reinterpret_cast<const unsigned char*>(subject_common_name.c_str()),
                      -1, -1, 0) == 1) &&
                 (X509_set_subject_name(cert, subj_name) == 1);
            X509_NAME_free(subj_name);
        }
    }

    if (ok) {
        X509_NAME* iss_name = X509_NAME_new();
        if (!iss_name) {
            ok = false;
        } else {
            ok = (X509_NAME_add_entry_by_txt(
                      iss_name, "CN", MBSTRING_ASC,
                      reinterpret_cast<const unsigned char*>(issuer_common_name.c_str()),
                      -1, -1, 0) == 1) &&
                 (X509_set_issuer_name(cert, iss_name) == 1);
            X509_NAME_free(iss_name);
        }
    }

    if (ok) {
        X509V3_CTX v3ctx;
        X509V3_set_ctx_nodb(&v3ctx);
        X509V3_set_ctx(&v3ctx, is_ca ? cert : nullptr, cert, nullptr, nullptr, 0);
        const char* bc_val = is_ca ? "critical,CA:TRUE" : "critical,CA:FALSE";
        X509_EXTENSION* ext = X509V3_EXT_conf_nid(nullptr, &v3ctx, NID_basic_constraints, bc_val);
        if (ext) {
            ok = (X509_add_ext(cert, ext, -1) == 1);
            X509_EXTENSION_free(ext);
        } else {
            ok = false;
        }
    }

    if (ok) {
        ok = (X509_sign(cert, issuer_pkey, EVP_sha256()) > 0);
    }

    if (ok) {
        BIO* out_bio = BIO_new(BIO_s_mem());
        if (out_bio) {
            if (PEM_write_bio_X509(out_bio, cert) == 1) {
                char* ptr = nullptr;
                const long len = BIO_get_mem_data(out_bio, &ptr);
                if (len > 0 && ptr) {
                    out_cert_pem.assign(ptr, static_cast<size_t>(len));
                }
            }
            BIO_free(out_bio);
        }
        ok = !out_cert_pem.empty();
    }

    X509_free(cert);
    EVP_PKEY_free(issuer_pkey);
    EVP_PKEY_free(subj_pkey);
    return ok;
}

OnnxArmingValidationResult OnnxContainerGuard::validate_and_load_for_arming(
    const OnnxContainerManifest& manifest,
    ExecutionTargetMode mode)
{
    OnnxArmingValidationResult res{};

    // 1. Bright-Line Regulatory Lockout: synthetic benchmark ONNX models can NEVER arm physical silicon
    if (mode == ExecutionTargetMode::PHYSICAL_SILICON && manifest.is_synthetic_benchmark_only) {
        res.reason = kSyntheticSiliconVetoMsg;
        return res;
    }

    // 2. Atomically read ONNX container bytes once into immutable RAM buffer (eliminates file-path TOCTOU)
    auto model_bytes = std::make_shared<std::vector<uint8_t>>();
    if (!read_file_atomic_bytes(manifest.onnx_path, *model_bytes)) {
        res.reason = "ONNX_CONTAINER_MISSING: Unable to open ONNX file at '" + manifest.onnx_path + "'";
        return res;
    }

    const std::string actual_sha256 = compute_buffer_sha256_hex(model_bytes->data(), model_bytes->size());
    res.computed_sha256_hex = actual_sha256;
    if (actual_sha256.empty()) {
        res.reason = "ONNX_SHA256_ERROR: Unable to compute SHA-256 digest";
        return res;
    }

    if (manifest.expected_sha256_hex.size() != 64U ||
        to_lower_hex(manifest.expected_sha256_hex) != actual_sha256) {
        res.reason = "ONNX_SHA256_MISMATCH: Expected '" + manifest.expected_sha256_hex +
                     "', computed '" + actual_sha256 + "'";
        return res;
    }

    // 3. Enforce non-empty ECDSA P-256 signature & Root-CA / Pinned Trusted Authority verification
    const bool has_pubkey = !manifest.technician_pubkey_pem.empty();
    const bool has_cert   = !manifest.technician_cert_pem.empty();
    const bool has_sig    = !manifest.technician_ecdsa_sig_hex.empty();

    std::vector<std::string> enrolled_authorities;
    bool require_pinned = false;
    {
        auto& reg = authority_registry();
        std::lock_guard<std::mutex> lock(reg.mtx);
        enrolled_authorities = reg.entries;
        require_pinned = reg.require_pinned.load(std::memory_order_acquire);
    }

    const bool enforce_pinning =
        require_pinned || (mode == ExecutionTargetMode::PHYSICAL_SILICON && !enrolled_authorities.empty());

    // Hard requirement: PHYSICAL_SILICON (and pinned authority mode) can NEVER bypass ECDSA with empty fields!
    if (mode == ExecutionTargetMode::PHYSICAL_SILICON || enforce_pinning) {
        if (!has_sig || (!has_pubkey && !has_cert)) {
            res.reason = "ECDSA_SIGNATURE_REQUIRED: PHYSICAL_SILICON / pinned authority requires non-empty "
                         "technician_ecdsa_sig_hex and technician_pubkey_pem (or technician_cert_pem)";
            return res;
        }
    }

    if (has_pubkey || has_cert || has_sig) {
        if (!has_sig || (!has_pubkey && !has_cert)) {
            res.reason = "ECDSA_MANIFEST_INCOMPLETE: Both technician public key/cert and ECDSA signature are required";
            return res;
        }

        std::string cert_extracted_pubkey_pem;
        if (has_cert) {
            EVP_PKEY* leaf_pk = parse_pubkey_or_cert_pem(manifest.technician_cert_pem);
            if (!leaf_pk) {
                res.reason = "X509_CERTIFICATE_INVALID: Failed to parse technician_cert_pem";
                return res;
            }
            cert_extracted_pubkey_pem = evp_pubkey_to_pem(leaf_pk);
            EVP_PKEY_free(leaf_pk);
            if (cert_extracted_pubkey_pem.empty()) {
                res.reason = "X509_CERTIFICATE_INVALID: Empty public key in technician_cert_pem";
                return res;
            }
            if (has_pubkey && !pubkeys_equal_pem(manifest.technician_pubkey_pem, cert_extracted_pubkey_pem)) {
                res.reason = "X509_PUBKEY_MISMATCH: technician_pubkey_pem does not match technician_cert_pem";
                return res;
            }
        }

        const std::string& effective_pubkey_pem = has_pubkey ? manifest.technician_pubkey_pem : cert_extracted_pubkey_pem;

        if (enforce_pinning) {
            if (enrolled_authorities.empty()) {
                res.reason = "UNTRUSTED_SIGNER_AUTHORITY: Pinned authority required but key ring is empty";
                return res;
            }

            bool authority_verified = false;
            for (const auto& auth_pem : enrolled_authorities) {
                // Direct pinned signer public key match (only against non-CA pinned public keys or exact pinned cert key)
                if (auth_pem.find("BEGIN PUBLIC KEY") != std::string::npos &&
                    pubkeys_equal_pem(effective_pubkey_pem, auth_pem)) {
                    authority_verified = true;
                    break;
                }
                // X.509 certificate chain verification against enrolled Root-CA cert or Root-CA public key
                if (has_cert && verify_x509_cert_signed_by_authority(manifest.technician_cert_pem, auth_pem)) {
                    authority_verified = true;
                    break;
                }
            }

            if (!authority_verified) {
                res.reason = "UNTRUSTED_SIGNER_AUTHORITY: Signer key is neither pinned nor certified by an enrolled Root-CA";
                return res;
            }
        }

        const std::string payload_exact = manifest.expected_sha256_hex + ":" + manifest.customer_signoff_id;
        const std::string payload_lower = actual_sha256 + ":" + manifest.customer_signoff_id;
        const bool sig_ok =
            verify_ecdsa_p256_sig_hex(payload_exact, manifest.technician_ecdsa_sig_hex, effective_pubkey_pem) ||
            verify_ecdsa_p256_sig_hex(payload_lower, manifest.technician_ecdsa_sig_hex, effective_pubkey_pem);
        if (!sig_ok) {
            res.reason = "ECDSA_SIGNATURE_VERIFICATION_FAILED: Invalid P-256 signature for sign-off '" +
                         manifest.customer_signoff_id + "'";
            return res;
        }
    }

    res.allowed = true;
    res.reason = "OK";
    res.verified_model_bytes = std::move(model_bytes);
    return res;
}

bool OnnxContainerGuard::validate_for_arming(
    const OnnxContainerManifest& manifest,
    ExecutionTargetMode mode,
    std::string& out_reason)
{
    const OnnxArmingValidationResult res = validate_and_load_for_arming(manifest, mode);
    out_reason = res.reason;
    return res.allowed;
}

} // namespace SurgicalCore::AI
