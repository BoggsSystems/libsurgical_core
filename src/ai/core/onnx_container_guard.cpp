#include "onnx_container_guard.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <fstream>
#include <iomanip>
#include <openssl/bio.h>
#include <openssl/ec.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <sstream>
#include <vector>

namespace SurgicalCore::AI {

namespace {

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

std::string OnnxContainerGuard::compute_file_sha256_hex(const std::string& file_path) {
    if (file_path.empty()) {
        return {};
    }
    std::ifstream ifs(file_path, std::ios::binary);
    if (!ifs.is_open()) {
        return {};
    }

    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        return {};
    }
    if (EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr) != 1) {
        EVP_MD_CTX_free(ctx);
        return {};
    }

    std::array<char, 8192> buf{};
    while (ifs.good()) {
        ifs.read(buf.data(), static_cast<std::streamsize>(buf.size()));
        const std::streamsize got = ifs.gcount();
        if (got > 0) {
            if (EVP_DigestUpdate(ctx, buf.data(), static_cast<size_t>(got)) != 1) {
                EVP_MD_CTX_free(ctx);
                return {};
            }
        }
    }
    if (ifs.bad()) {
        EVP_MD_CTX_free(ctx);
        return {};
    }

    unsigned char digest[EVP_MAX_MD_SIZE]{};
    unsigned int digest_len = 0;
    const bool ok = (EVP_DigestFinal_ex(ctx, digest, &digest_len) == 1);
    EVP_MD_CTX_free(ctx);
    if (!ok) {
        return {};
    }
    return bytes_to_hex(digest, digest_len);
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

bool OnnxContainerGuard::validate_for_arming(
    const OnnxContainerManifest& manifest,
    ExecutionTargetMode mode,
    std::string& out_reason)
{
    // 1. Bright-Line Regulatory Lockout: synthetic benchmark ONNX models can NEVER arm physical silicon
    if (mode == ExecutionTargetMode::PHYSICAL_SILICON && manifest.is_synthetic_benchmark_only) {
        out_reason = kSyntheticSiliconVetoMsg;
        return false;
    }

    // 2. Verify ONNX container exists on disk and matches expected SHA-256 digest
    const std::string actual_sha256 = compute_file_sha256_hex(manifest.onnx_path);
    if (actual_sha256.empty()) {
        out_reason = "ONNX_CONTAINER_MISSING: Unable to open ONNX file at '" + manifest.onnx_path + "'";
        return false;
    }

    if (manifest.expected_sha256_hex.size() != 64U ||
        to_lower_hex(manifest.expected_sha256_hex) != actual_sha256) {
        out_reason = "ONNX_SHA256_MISMATCH: Expected '" + manifest.expected_sha256_hex +
                     "', computed '" + actual_sha256 + "'";
        return false;
    }

    // 3. Verify technician ECDSA P-256 signature over {expected_sha256_hex + ":" + customer_signoff_id}
    const bool has_pubkey = !manifest.technician_pubkey_pem.empty();
    const bool has_sig    = !manifest.technician_ecdsa_sig_hex.empty();
    if (has_pubkey || has_sig) {
        if (!has_pubkey || !has_sig) {
            out_reason = "ECDSA_MANIFEST_INCOMPLETE: Both technician_pubkey_pem and technician_ecdsa_sig_hex are required";
            return false;
        }
        const std::string payload_exact = manifest.expected_sha256_hex + ":" + manifest.customer_signoff_id;
        const std::string payload_lower = actual_sha256 + ":" + manifest.customer_signoff_id;
        const bool sig_ok =
            verify_ecdsa_p256_sig_hex(payload_exact, manifest.technician_ecdsa_sig_hex, manifest.technician_pubkey_pem) ||
            verify_ecdsa_p256_sig_hex(payload_lower, manifest.technician_ecdsa_sig_hex, manifest.technician_pubkey_pem);
        if (!sig_ok) {
            out_reason = "ECDSA_SIGNATURE_VERIFICATION_FAILED: Invalid P-256 signature for sign-off '" +
                         manifest.customer_signoff_id + "'";
            return false;
        }
    }

    out_reason = "OK";
    return true;
}

} // namespace SurgicalCore::AI
