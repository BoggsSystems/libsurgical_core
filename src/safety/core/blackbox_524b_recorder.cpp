#include "blackbox_524b_recorder.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <limits>
#include <openssl/bio.h>
#include <openssl/ec.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <sstream>

namespace SurgicalCore::Safety {

namespace {

constexpr const char* kGenesisHashHex =
    "0000000000000000000000000000000000000000000000000000000000000000";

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
    auto nibble = [](unsigned char c, unsigned char& v) -> bool {
        if (c >= '0' && c <= '9') { v = static_cast<unsigned char>(c - '0'); return true; }
        if (c >= 'a' && c <= 'f') { v = static_cast<unsigned char>(10 + (c - 'a')); return true; }
        if (c >= 'A' && c <= 'F') { v = static_cast<unsigned char>(10 + (c - 'A')); return true; }
        return false;
    };
    for (size_t i = 0; i < hex.size(); i += 2U) {
        unsigned char hi = 0;
        unsigned char lo = 0;
        if (!nibble(static_cast<unsigned char>(hex[i]), hi) ||
            !nibble(static_cast<unsigned char>(hex[i + 1U]), lo)) {
            return false;
        }
        out.push_back(static_cast<unsigned char>((hi << 4U) | lo));
    }
    return true;
}

std::string sha256_bytes_hex(const void* data, size_t len) {
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        return {};
    }
    unsigned char digest[EVP_MAX_MD_SIZE]{};
    unsigned int digest_len = 0;
    const bool ok =
        (EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr) == 1) &&
        (len == 0 || EVP_DigestUpdate(ctx, data, len) == 1) &&
        (EVP_DigestFinal_ex(ctx, digest, &digest_len) == 1);
    EVP_MD_CTX_free(ctx);
    return ok ? bytes_to_hex(digest, digest_len) : std::string{};
}

std::string compute_chain_hash_hex(
    const std::string& prev_hash_hex,
    const std::vector<BlackBox524BFrame>& frames,
    const std::string& hazard_id)
{
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        return {};
    }
    unsigned char digest[EVP_MAX_MD_SIZE]{};
    unsigned int digest_len = 0;

    bool ok = (EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr) == 1) &&
              (EVP_DigestUpdate(ctx, prev_hash_hex.data(), prev_hash_hex.size()) == 1);
    if (ok && !frames.empty()) {
        ok = (EVP_DigestUpdate(ctx, frames.data(), frames.size() * sizeof(BlackBox524BFrame)) == 1);
    }
    if (ok) {
        ok = (EVP_DigestUpdate(ctx, hazard_id.data(), hazard_id.size()) == 1) &&
             (EVP_DigestFinal_ex(ctx, digest, &digest_len) == 1);
    }
    EVP_MD_CTX_free(ctx);
    return ok ? bytes_to_hex(digest, digest_len) : std::string{};
}

std::string json_escape(const std::string& s) {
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

} // namespace

BlackBox524BRecorder::BlackBox524BRecorder() {
    EVP_PKEY* pkey = EVP_EC_gen("P-256");
    if (pkey) {
        BIO* priv_bio = BIO_new(BIO_s_mem());
        BIO* pub_bio  = BIO_new(BIO_s_mem());
        if (priv_bio && pub_bio &&
            PEM_write_bio_PrivateKey(priv_bio, pkey, nullptr, nullptr, 0, nullptr, nullptr) == 1 &&
            PEM_write_bio_PUBKEY(pub_bio, pkey) == 1) {
            char* priv_ptr = nullptr;
            const long priv_len = BIO_get_mem_data(priv_bio, &priv_ptr);
            char* pub_ptr = nullptr;
            const long pub_len = BIO_get_mem_data(pub_bio, &pub_ptr);
            if (priv_len > 0 && priv_ptr) {
                privkey_pem_.assign(priv_ptr, static_cast<size_t>(priv_len));
            }
            if (pub_len > 0 && pub_ptr) {
                pubkey_pem_.assign(pub_ptr, static_cast<size_t>(pub_len));
            }
        }
        if (priv_bio) BIO_free(priv_bio);
        if (pub_bio)  BIO_free(pub_bio);
        EVP_PKEY_free(pkey);
    }
}

uint32_t BlackBox524BRecorder::compute_frame_crc32(const BlackBox524BFrame& frame) noexcept {
    constexpr size_t kPayloadBytes = offsetof(BlackBox524BFrame, crc32);
    static_assert(kPayloadBytes == 60, "CRC-32 must cover the first 60 bytes of BlackBox524BFrame");

    const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < kPayloadBytes; ++i) {
        crc ^= static_cast<uint32_t>(bytes[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1U)));
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

bool BlackBox524BRecorder::verify_frame_crc32(const BlackBox524BFrame& frame) noexcept {
    return frame.zero_phi_guard == kZeroPhiMagic &&
           frame.crc32 == compute_frame_crc32(frame);
}

void BlackBox524BRecorder::record_frame(BlackBox524BFrame frame) noexcept {
    const uint64_t seq = write_seq_.fetch_add(1, std::memory_order_acq_rel);
    frame.frame_seq_lo = static_cast<uint32_t>(seq & 0xFFFFFFFFULL);
    frame.zero_phi_guard = kZeroPhiMagic;
    frame.crc32 = compute_frame_crc32(frame);
    ring_[seq & (kRingCapacity - 1U)] = frame;
}

void BlackBox524BRecorder::record_from_fpga(
    SurgicalCore::HAL::IFPGABus& fpga,
    uint64_t monotonic_ns,
    uint64_t rtl_clk_tick,
    int16_t ch_a,
    int16_t ch_b,
    uint16_t ch_c,
    uint8_t phy_id,
    uint8_t gate_state,
    uint32_t loop_latency_us) noexcept
{
    using namespace SurgicalCore::HAL;
    BlackBox524BFrame f{};
    f.monotonic_ns         = monotonic_ns;
    f.rtl_clk_tick         = rtl_clk_tick;
    f.bar0_status_flags    = fpga.read_reg32(FPGARegisters::REG_STATUS_FLAGS);
    f.bar0_interlock_cause = fpga.read_reg32(FPGARegisters::REG_INTERLOCK_CAUSE);
    f.min_sdf_um           = static_cast<int32_t>(fpga.read_reg32(FPGARegisters::REG_MIN_SDF_UM));
    f.motion_disp_um       = fpga.read_reg32(FPGARegisters::REG_MOTION_DISPLACEMENT_UM);
    f.ch_a                 = ch_a;
    f.ch_b                 = ch_b;
    f.ch_c                 = ch_c;
    f.phy_id               = phy_id;
    f.gate_state           = gate_state;
    f.fifo_depth           = fpga.read_reg32(FPGARegisters::REG_FIFO_DEPTH);
    f.fault_clk_delta      = fpga.read_reg32(FPGARegisters::REG_FAULT_CLK_DELTA);
    f.loop_latency_us      = loop_latency_us;
    record_frame(f);
}

size_t BlackBox524BRecorder::current_window_size() const noexcept {
    const uint64_t total = write_seq_.load(std::memory_order_acquire);
    return static_cast<size_t>(std::min<uint64_t>(total, kRingCapacity));
}

std::string BlackBox524BRecorder::sign_ecdsa_p256_hex(const std::string& payload) const {
    if (privkey_pem_.empty()) {
        return {};
    }
    BIO* bio = BIO_new_mem_buf(privkey_pem_.data(), static_cast<int>(privkey_pem_.size()));
    if (!bio) {
        return {};
    }
    EVP_PKEY* pkey = PEM_read_bio_PrivateKey(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    if (!pkey) {
        return {};
    }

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
    return ok ? bytes_to_hex(sig.data(), sig_len) : std::string{};
}

bool BlackBox524BRecorder::verify_ecdsa_p256_hex(
    const std::string& payload,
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
    const bool ok =
        (EVP_DigestVerifyInit(mctx, nullptr, EVP_sha256(), nullptr, pkey) == 1) &&
        (EVP_DigestVerifyUpdate(mctx, payload.data(), payload.size()) == 1) &&
        (EVP_DigestVerifyFinal(mctx, sig_bytes.data(), sig_bytes.size()) == 1);
    EVP_MD_CTX_free(mctx);
    EVP_PKEY_free(pkey);
    return ok;
}

FrozenFaultLedgerEntry BlackBox524BRecorder::freeze_fault_window(const std::string& iso14971_hazard_id) {
    std::lock_guard<std::mutex> lock(ledger_mutex_);

    const uint64_t total = write_seq_.load(std::memory_order_acquire);
    const size_t count = static_cast<size_t>(std::min<uint64_t>(total, kRingCapacity));
    const uint64_t start_seq = (total > kRingCapacity) ? (total - kRingCapacity) : 0ULL;

    FrozenFaultLedgerEntry entry{};
    entry.entry_index = ledger_.size();
    entry.freeze_timestamp_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
    entry.iso14971_hazard_id = iso14971_hazard_id;
    entry.min_observed_sdf_um = (count > 0) ? std::numeric_limits<int32_t>::max() : 0;
    entry.window_frames.reserve(count);

    for (size_t i = 0; i < count; ++i) {
        const BlackBox524BFrame f = ring_[(start_seq + i) & (kRingCapacity - 1U)];
        entry.window_frames.push_back(f);
        if (f.bar0_interlock_cause != 0) {
            entry.latched_interlock_cause = f.bar0_interlock_cause;
        }
        entry.max_fault_clk_delta = std::max(entry.max_fault_clk_delta, f.fault_clk_delta);
        entry.min_observed_sdf_um = std::min(entry.min_observed_sdf_um, f.min_sdf_um);
        entry.max_motion_disp_um  = std::max(entry.max_motion_disp_um, f.motion_disp_um);
    }

    entry.prev_chain_hash_sha256 = ledger_.empty() ? kGenesisHashHex : ledger_.back().chain_hash_sha256;
    entry.window_sha256_hex = sha256_bytes_hex(
        entry.window_frames.empty() ? nullptr : entry.window_frames.data(),
        entry.window_frames.size() * sizeof(BlackBox524BFrame)
    );
    entry.chain_hash_sha256 = compute_chain_hash_hex(
        entry.prev_chain_hash_sha256,
        entry.window_frames,
        entry.iso14971_hazard_id
    );
    entry.ecdsa_p256_sig_hex = sign_ecdsa_p256_hex(entry.chain_hash_sha256);

    ledger_.push_back(entry);
    return entry;
}

bool BlackBox524BRecorder::verify_ledger_integrity() const {
    std::lock_guard<std::mutex> lock(ledger_mutex_);

    std::string expected_prev = kGenesisHashHex;
    for (size_t idx = 0; idx < ledger_.size(); ++idx) {
        const auto& e = ledger_[idx];
        if (e.entry_index != idx || e.prev_chain_hash_sha256 != expected_prev) {
            return false;
        }
        for (const auto& frame : e.window_frames) {
            if (!verify_frame_crc32(frame)) {
                return false;
            }
        }
        const std::string expected_window_sha = sha256_bytes_hex(
            e.window_frames.empty() ? nullptr : e.window_frames.data(),
            e.window_frames.size() * sizeof(BlackBox524BFrame)
        );
        if (expected_window_sha != e.window_sha256_hex) {
            return false;
        }
        const std::string expected_chain = compute_chain_hash_hex(
            expected_prev,
            e.window_frames,
            e.iso14971_hazard_id
        );
        if (expected_chain.empty() || expected_chain != e.chain_hash_sha256) {
            return false;
        }
        if (!verify_ecdsa_p256_hex(e.chain_hash_sha256, e.ecdsa_p256_sig_hex, pubkey_pem_)) {
            return false;
        }
        expected_prev = e.chain_hash_sha256;
    }
    return true;
}

std::vector<FrozenFaultLedgerEntry> BlackBox524BRecorder::get_ledger_snapshot() const {
    std::lock_guard<std::mutex> lock(ledger_mutex_);
    return ledger_;
}

bool BlackBox524BRecorder::tamper_ledger_entry_for_audit_test(size_t entry_idx, int32_t forged_min_sdf_um) {
    std::lock_guard<std::mutex> lock(ledger_mutex_);
    if (entry_idx >= ledger_.size() || ledger_[entry_idx].window_frames.empty()) {
        return false;
    }
    ledger_[entry_idx].window_frames[0].min_sdf_um = forged_min_sdf_um;
    return true;
}

std::string BlackBox524BRecorder::synthesize_vv_certificate_json() const {
    const bool integrity_ok = verify_ledger_integrity();
    std::lock_guard<std::mutex> lock(ledger_mutex_);

    const uint64_t total_frames = write_seq_.load(std::memory_order_acquire);
    const std::string tip_hash = ledger_.empty() ? kGenesisHashHex : ledger_.back().chain_hash_sha256;

    std::ostringstream body;
    body << "{"
         << "\"schema\":\"SurgicalCore.OS.v1.0.VVComplianceCertificate\","
         << "\"standards\":[\"ISO 14971:2019\",\"IEC 62304:2006+AMD1:2015 Class C\",\"FDA Section 524B Cybersecurity\"],"
         << "\"zero_phi_invariant\":{"
         << "\"frame_size_bytes\":" << sizeof(BlackBox524BFrame) << ","
         << "\"trivially_copyable\":true,"
         << "\"contains_phi\":false"
         << "},"
         << "\"ring_capacity_frames\":" << kRingCapacity << ","
         << "\"total_frames_recorded\":" << total_frames << ","
         << "\"frozen_fault_entries_count\":" << ledger_.size() << ","
         << "\"ledger_integrity_verified\":" << (integrity_ok ? "true" : "false") << ","
         << "\"tip_chain_hash_sha256\":\"" << tip_hash << "\","
         << "\"hazards\":[";

    for (size_t i = 0; i < ledger_.size(); ++i) {
        if (i > 0) body << ",";
        const auto& e = ledger_[i];
        body << "{"
             << "\"entry_index\":" << e.entry_index << ","
             << "\"iso14971_hazard_id\":\"" << json_escape(e.iso14971_hazard_id) << "\","
             << "\"latched_interlock_cause\":" << e.latched_interlock_cause << ","
             << "\"max_fault_clk_delta\":" << e.max_fault_clk_delta << ","
             << "\"min_observed_sdf_um\":" << e.min_observed_sdf_um << ","
             << "\"window_frames_count\":" << e.window_frames.size() << ","
             << "\"chain_hash_sha256\":\"" << e.chain_hash_sha256 << "\","
             << "\"ecdsa_p256_sig_hex\":\"" << e.ecdsa_p256_sig_hex << "\""
             << "}";
    }
    body << "]}";

    const std::string canonical_body = body.str();
    const std::string cert_digest = sha256_bytes_hex(canonical_body.data(), canonical_body.size());
    const std::string cert_sig = sign_ecdsa_p256_hex(cert_digest);

    std::ostringstream cert;
    cert << "{\n"
         << "  \"certificate_body\": " << canonical_body << ",\n"
         << "  \"certificate_body_sha256\": \"" << cert_digest << "\",\n"
         << "  \"certificate_ecdsa_p256_sig_hex\": \"" << cert_sig << "\",\n"
         << "  \"device_pubkey_pem\": \"" << json_escape(pubkey_pem_) << "\"\n"
         << "}\n";
    return cert.str();
}

} // namespace SurgicalCore::Safety
