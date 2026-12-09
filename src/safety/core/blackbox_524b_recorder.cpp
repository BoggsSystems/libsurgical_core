#include "blackbox_524b_recorder.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <limits>
#include <openssl/bio.h>
#include <openssl/crypto.h>
#include <openssl/ec.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/rand.h>
#include <sstream>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

namespace SurgicalCore::Safety {

namespace {

constexpr const char* kGenesisHashHex =
    "0000000000000000000000000000000000000000000000000000000000000000";

enum WalRecordType : uint16_t {
    WAL_REC_IDENTITY_PUBKEY = 1,
    WAL_REC_FRAME_64B       = 2,
    WAL_REC_CHECKPOINT      = 3
};

struct WalRecordHeader {
    uint32_t magic{BlackBox524BRecorder::kWalRecordMagic};
    uint16_t record_type{0};
    uint16_t flags{0};
    uint32_t payload_bytes{0};
    uint32_t payload_crc32{0};
};
static_assert(sizeof(WalRecordHeader) == 16, "WAL record header must be 16 bytes");

struct WalCheckpointPrefix {
    uint64_t entry_index{0};
    uint64_t freeze_timestamp_ns{0};
    uint32_t latched_interlock_cause{0};
    uint32_t max_fault_clk_delta{0};
    int32_t  min_observed_sdf_um{0};
    uint32_t max_motion_disp_um{0};
    uint32_t window_frame_count{0};
    uint32_t hazard_id_len{0};
    uint32_t sig_hex_len{0};
    uint32_t reserved{0};
    char     prev_chain_hash[64]{};
    char     window_sha256[64]{};
    char     chain_hash[64]{};
};
static_assert(sizeof(WalCheckpointPrefix) == 240, "WAL checkpoint prefix must be 240 bytes");

struct SealedIdentityHeader {
    char     magic[8]; // "SC524KEY"
    uint32_t version{1};
    uint32_t ciphertext_len{0};
    uint8_t  iv[12]{};
    uint8_t  tag[16]{};
};
static_assert(sizeof(SealedIdentityHeader) == 44, "Sealed key header must be 44 bytes");

uint32_t crc32_ieee(const uint8_t* bytes, size_t len) noexcept {
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(bytes[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1U)));
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

bool write_all_fd(int fd, const void* data, size_t len) noexcept {
    const auto* ptr = static_cast<const uint8_t*>(data);
    size_t written = 0;
    while (written < len) {
        const ssize_t n = ::write(fd, ptr + written, len - written);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (n == 0) {
            return false;
        }
        written += static_cast<size_t>(n);
    }
    return true;
}

bool read_exact_fd(int fd, void* data, size_t len, size_t& out_got) noexcept {
    auto* ptr = static_cast<uint8_t*>(data);
    out_got = 0;
    while (out_got < len) {
        const ssize_t n = ::read(fd, ptr + out_got, len - out_got);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (n == 0) {
            break;
        }
        out_got += static_cast<size_t>(n);
    }
    return out_got == len;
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
    for (auto& s : slot_commit_seq_) {
        s.store(0ULL, std::memory_order_relaxed);
    }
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

BlackBox524BRecorder::~BlackBox524BRecorder() {
    disable_persistent_wal();
    if (!privkey_pem_.empty()) {
        OPENSSL_cleanse(privkey_pem_.data(), privkey_pem_.size());
    }
}

bool BlackBox524BRecorder::set_hardware_keystore(
    std::shared_ptr<SurgicalCore::Security::IHardwareKeyStore> keystore,
    std::string key_label)
{
    if (!keystore || !keystore->is_initialized() || key_label.empty()) {
        return false;
    }
    SurgicalCore::Security::KeyMetadata meta;
    std::string err;
    if (!keystore->ensure_ecdsa_p256_key(key_label, meta, err) || meta.public_key_spki_pem.empty()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(ledger_mutex_);
    if (!privkey_pem_.empty()) {
        OPENSSL_cleanse(privkey_pem_.data(), privkey_pem_.size());
        privkey_pem_.clear();
        privkey_pem_.shrink_to_fit();
    }
    pubkey_pem_ = std::move(meta.public_key_spki_pem);
    hardware_keystore_ = std::move(keystore);
    hardware_key_label_ = std::move(key_label);
    return true;
}

bool BlackBox524BRecorder::has_hardware_keystore() const noexcept {
    std::lock_guard<std::mutex> lock(ledger_mutex_);
    return hardware_keystore_ != nullptr;
}

bool BlackBox524BRecorder::load_or_seal_identity_key(
    const std::string& sealed_key_path,
    const std::array<uint8_t, 32>& kek)
{
    if (sealed_key_path.empty()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(ledger_mutex_);

    struct stat st{};
    if (::stat(sealed_key_path.c_str(), &st) == 0) {
        if (!S_ISREG(st.st_mode) ||
            st.st_size <= static_cast<off_t>(sizeof(SealedIdentityHeader)) ||
            st.st_size > static_cast<off_t>(sizeof(SealedIdentityHeader) + 16384)) {
            return false;
        }
        const int fd = ::open(sealed_key_path.c_str(), O_RDONLY);
        if (fd < 0) {
            return false;
        }

        SealedIdentityHeader hdr{};
        size_t got = 0;
        if (!read_exact_fd(fd, &hdr, sizeof(hdr), got)) {
            ::close(fd);
            return false;
        }
        if (std::memcmp(hdr.magic, "SC524KEY", 8) != 0 || hdr.version != 1U ||
            static_cast<off_t>(sizeof(hdr) + hdr.ciphertext_len) != st.st_size ||
            hdr.ciphertext_len == 0U) {
            ::close(fd);
            return false;
        }

        std::vector<uint8_t> ciphertext(hdr.ciphertext_len);
        if (!read_exact_fd(fd, ciphertext.data(), ciphertext.size(), got)) {
            ::close(fd);
            return false;
        }
        ::close(fd);

        EVP_CIPHER_CTX* cctx = EVP_CIPHER_CTX_new();
        if (!cctx) {
            return false;
        }

        std::vector<uint8_t> plaintext(ciphertext.size());
        int out_len1 = 0;
        int out_len2 = 0;
        int aad_len = 0;
        uint8_t tag_copy[16]{};
        std::memcpy(tag_copy, hdr.tag, sizeof(tag_copy));

        const bool dec_ok =
            (EVP_DecryptInit_ex(cctx, EVP_aes_256_gcm(), nullptr, nullptr, nullptr) == 1) &&
            (EVP_CIPHER_CTX_ctrl(cctx, EVP_CTRL_GCM_SET_IVLEN, static_cast<int>(sizeof(hdr.iv)), nullptr) == 1) &&
            (EVP_DecryptInit_ex(cctx, nullptr, nullptr, kek.data(), hdr.iv) == 1) &&
            (EVP_DecryptUpdate(cctx, nullptr, &aad_len, reinterpret_cast<const uint8_t*>(&hdr), 16) == 1) &&
            (EVP_DecryptUpdate(cctx, plaintext.data(), &out_len1,
                               ciphertext.data(), static_cast<int>(ciphertext.size())) == 1) &&
            (EVP_CIPHER_CTX_ctrl(cctx, EVP_CTRL_GCM_SET_TAG, sizeof(tag_copy), tag_copy) == 1) &&
            (EVP_DecryptFinal_ex(cctx, plaintext.data() + out_len1, &out_len2) == 1);
        EVP_CIPHER_CTX_free(cctx);

        if (!dec_ok) {
            return false;
        }

        const size_t total_plain = static_cast<size_t>(out_len1 + out_len2);
        std::string loaded_priv(reinterpret_cast<const char*>(plaintext.data()), total_plain);
        OPENSSL_cleanse(plaintext.data(), plaintext.size());

        BIO* pbio = BIO_new_mem_buf(loaded_priv.data(), static_cast<int>(loaded_priv.size()));
        if (!pbio) {
            return false;
        }
        EVP_PKEY* pkey = PEM_read_bio_PrivateKey(pbio, nullptr, nullptr, nullptr);
        BIO_free(pbio);
        if (!pkey) {
            return false;
        }
        if (EVP_PKEY_is_a(pkey, "EC") != 1) {
            EVP_PKEY_free(pkey);
            return false;
        }

        BIO* pub_bio = BIO_new(BIO_s_mem());
        std::string loaded_pub;
        if (pub_bio && PEM_write_bio_PUBKEY(pub_bio, pkey) == 1) {
            char* ptr = nullptr;
            const long plen = BIO_get_mem_data(pub_bio, &ptr);
            if (plen > 0 && ptr) {
                loaded_pub.assign(ptr, static_cast<size_t>(plen));
            }
        }
        if (pub_bio) BIO_free(pub_bio);
        EVP_PKEY_free(pkey);

        if (loaded_pub.empty()) {
            return false;
        }

        privkey_pem_ = std::move(loaded_priv);
        pubkey_pem_  = std::move(loaded_pub);
        return true;
    }

    // Seal current ECDSA P-256 identity key with AES-256-GCM under hardware/OP-TEE KEK
    if (privkey_pem_.empty() || pubkey_pem_.empty()) {
        return false;
    }

    SealedIdentityHeader hdr{};
    std::memcpy(hdr.magic, "SC524KEY", 8);
    hdr.version = 1U;
    hdr.ciphertext_len = static_cast<uint32_t>(privkey_pem_.size());
    if (RAND_bytes(hdr.iv, static_cast<int>(sizeof(hdr.iv))) != 1) {
        return false;
    }

    EVP_CIPHER_CTX* cctx = EVP_CIPHER_CTX_new();
    if (!cctx) {
        return false;
    }

    std::vector<uint8_t> ciphertext(privkey_pem_.size());
    int out_len1 = 0;
    int out_len2 = 0;
    int aad_len = 0;
    const bool enc_ok =
        (EVP_EncryptInit_ex(cctx, EVP_aes_256_gcm(), nullptr, nullptr, nullptr) == 1) &&
        (EVP_CIPHER_CTX_ctrl(cctx, EVP_CTRL_GCM_SET_IVLEN, static_cast<int>(sizeof(hdr.iv)), nullptr) == 1) &&
        (EVP_EncryptInit_ex(cctx, nullptr, nullptr, kek.data(), hdr.iv) == 1) &&
        (EVP_EncryptUpdate(cctx, nullptr, &aad_len, reinterpret_cast<const uint8_t*>(&hdr), 16) == 1) &&
        (EVP_EncryptUpdate(cctx, ciphertext.data(), &out_len1,
                           reinterpret_cast<const uint8_t*>(privkey_pem_.data()),
                           static_cast<int>(privkey_pem_.size())) == 1) &&
        (EVP_EncryptFinal_ex(cctx, ciphertext.data() + out_len1, &out_len2) == 1) &&
        (static_cast<size_t>(out_len1 + out_len2) == privkey_pem_.size()) &&
        (EVP_CIPHER_CTX_ctrl(cctx, EVP_CTRL_GCM_GET_TAG, sizeof(hdr.tag), hdr.tag) == 1);
    EVP_CIPHER_CTX_free(cctx);

    if (!enc_ok) {
        return false;
    }

    const int fd = ::open(sealed_key_path.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0600);
    if (fd < 0) {
        return false;
    }
    const bool wrote =
        write_all_fd(fd, &hdr, sizeof(hdr)) &&
        write_all_fd(fd, ciphertext.data(), ciphertext.size()) &&
        (::fsync(fd) == 0);
    ::close(fd);
    return wrote;
}

bool BlackBox524BRecorder::append_wal_record_raw(
    uint16_t record_type,
    const void* payload,
    uint32_t payload_bytes,
    bool do_fsync) noexcept
{
    const int fd = wal_fd_.load(std::memory_order_acquire);
    if (fd < 0) {
        return false;
    }
    WalRecordHeader hdr{};
    hdr.magic = kWalRecordMagic;
    hdr.record_type = record_type;
    hdr.flags = 0U;
    hdr.payload_bytes = payload_bytes;
    hdr.payload_crc32 = (payload_bytes > 0U && payload != nullptr)
        ? crc32_ieee(static_cast<const uint8_t*>(payload), payload_bytes)
        : crc32_ieee(nullptr, 0U);

    std::vector<uint8_t> combined(sizeof(hdr) + payload_bytes);
    std::memcpy(combined.data(), &hdr, sizeof(hdr));
    if (payload_bytes > 0U && payload != nullptr) {
        std::memcpy(combined.data() + sizeof(hdr), payload, payload_bytes);
    }
    if (!write_all_fd(fd, combined.data(), combined.size())) {
        return false;
    }
    if (do_fsync && ::fsync(fd) != 0) {
        return false;
    }
    return true;
}

bool BlackBox524BRecorder::enable_persistent_wal(const std::string& wal_filepath, bool fsync_on_fault) {
    if (wal_filepath.empty()) {
        return false;
    }
    disable_persistent_wal();

    std::lock_guard<std::mutex> lock(ledger_mutex_);
    const int fd = ::open(wal_filepath.c_str(), O_CREAT | O_RDWR | O_APPEND, 0600);
    if (fd < 0) {
        return false;
    }

    struct stat st{};
    if (::fstat(fd, &st) != 0) {
        ::close(fd);
        return false;
    }

    wal_fsync_on_fault_.store(fsync_on_fault, std::memory_order_release);
    wal_filepath_ = wal_filepath;
    wal_fd_.store(fd, std::memory_order_release);

    if (st.st_size == 0 && !pubkey_pem_.empty()) {
        if (!append_wal_record_raw(
                WAL_REC_IDENTITY_PUBKEY,
                pubkey_pem_.data(),
                static_cast<uint32_t>(pubkey_pem_.size()),
                /*do_fsync=*/true)) {
            wal_fd_.store(-1, std::memory_order_release);
            ::close(fd);
            return false;
        }
    }
    return true;
}

void BlackBox524BRecorder::disable_persistent_wal() noexcept {
    const int fd = wal_fd_.exchange(-1, std::memory_order_acq_rel);
    if (fd >= 0) {
        (void)::fsync(fd);
        (void)::close(fd);
    }
}

bool BlackBox524BRecorder::is_persistent_wal_enabled() const noexcept {
    return wal_fd_.load(std::memory_order_acquire) >= 0;
}

bool BlackBox524BRecorder::sync_wal() noexcept {
    const int fd = wal_fd_.load(std::memory_order_acquire);
    return (fd >= 0) ? (::fsync(fd) == 0) : false;
}

bool BlackBox524BRecorder::recover_and_verify_wal(
    const std::string& wal_filepath,
    WalRecoveryReport& out_report,
    const std::string& expected_pubkey_pem)
{
    out_report = WalRecoveryReport{};
    out_report.tip_chain_hash_sha256 = kGenesisHashHex;

    if (wal_filepath.empty()) {
        out_report.error_reason = "WAL_PATH_EMPTY";
        return false;
    }

    const int fd = ::open(wal_filepath.c_str(), O_RDONLY);
    if (fd < 0) {
        out_report.error_reason = "WAL_OPEN_FAILED";
        return false;
    }

    struct stat st{};
    if (::fstat(fd, &st) != 0 || st.st_size < 0) {
        ::close(fd);
        out_report.error_reason = "WAL_STAT_FAILED";
        return false;
    }
    const uint64_t file_bytes = static_cast<uint64_t>(st.st_size);
    uint64_t offset = 0ULL;

    std::array<BlackBox524BFrame, kRingCapacity> replay_ring{};
    uint64_t replay_seq = 0ULL;
    std::string active_pubkey = expected_pubkey_pem;
    std::string expected_prev_hash = kGenesisHashHex;

    while (offset < file_bytes) {
        if (file_bytes - offset < sizeof(WalRecordHeader)) {
            ::close(fd);
            out_report.error_reason = "WAL_TRUNCATED_HEADER";
            return false;
        }

        WalRecordHeader hdr{};
        size_t got = 0;
        if (!read_exact_fd(fd, &hdr, sizeof(hdr), got)) {
            ::close(fd);
            out_report.error_reason = "WAL_HEADER_READ_ERROR";
            return false;
        }
        offset += sizeof(hdr);

        if (hdr.magic != kWalRecordMagic) {
            ::close(fd);
            out_report.error_reason = "WAL_BAD_MAGIC";
            return false;
        }
        if (hdr.payload_bytes > (64U * 1024U * 1024U) || (file_bytes - offset) < hdr.payload_bytes) {
            ::close(fd);
            out_report.error_reason = "WAL_TRUNCATED_PAYLOAD";
            return false;
        }

        std::vector<uint8_t> payload(hdr.payload_bytes);
        if (hdr.payload_bytes > 0U && !read_exact_fd(fd, payload.data(), payload.size(), got)) {
            ::close(fd);
            out_report.error_reason = "WAL_PAYLOAD_READ_ERROR";
            return false;
        }
        offset += hdr.payload_bytes;

        const uint32_t actual_crc = crc32_ieee(payload.data(), payload.size());
        if (actual_crc != hdr.payload_crc32) {
            ::close(fd);
            out_report.error_reason = "WAL_PAYLOAD_CRC32_CORRUPT";
            return false;
        }

        if (hdr.record_type == WAL_REC_IDENTITY_PUBKEY) {
            std::string file_pub(reinterpret_cast<const char*>(payload.data()), payload.size());
            if (!expected_pubkey_pem.empty() && file_pub != expected_pubkey_pem) {
                ::close(fd);
                out_report.error_reason = "WAL_IDENTITY_KEY_MISMATCH";
                return false;
            }
            active_pubkey = file_pub;
            out_report.device_pubkey_pem = file_pub;
        } else if (hdr.record_type == WAL_REC_FRAME_64B) {
            if (hdr.payload_bytes != sizeof(BlackBox524BFrame)) {
                ::close(fd);
                out_report.error_reason = "WAL_FRAME_SIZE_INVALID";
                return false;
            }
            BlackBox524BFrame f{};
            std::memcpy(&f, payload.data(), sizeof(f));
            if (!verify_frame_crc32(f)) {
                ::close(fd);
                out_report.error_reason = "WAL_FRAME_CRC32_OR_ZPHI_INVALID";
                return false;
            }
            replay_ring[replay_seq & (kRingCapacity - 1U)] = f;
            ++replay_seq;
        } else if (hdr.record_type == WAL_REC_CHECKPOINT) {
            if (hdr.payload_bytes < sizeof(WalCheckpointPrefix)) {
                ::close(fd);
                out_report.error_reason = "WAL_CHECKPOINT_TOO_SMALL";
                return false;
            }
            WalCheckpointPrefix pfx{};
            std::memcpy(&pfx, payload.data(), sizeof(pfx));

            const uint64_t expected_total =
                static_cast<uint64_t>(sizeof(WalCheckpointPrefix)) +
                static_cast<uint64_t>(pfx.hazard_id_len) +
                static_cast<uint64_t>(pfx.sig_hex_len) +
                static_cast<uint64_t>(pfx.window_frame_count) * sizeof(BlackBox524BFrame);
            if (expected_total != hdr.payload_bytes || pfx.window_frame_count > kRingCapacity) {
                ::close(fd);
                out_report.error_reason = "WAL_CHECKPOINT_LENGTH_MISMATCH";
                return false;
            }

            const uint8_t* cursor = payload.data() + sizeof(WalCheckpointPrefix);
            FrozenFaultLedgerEntry entry{};
            entry.entry_index = pfx.entry_index;
            entry.freeze_timestamp_ns = pfx.freeze_timestamp_ns;
            entry.latched_interlock_cause = pfx.latched_interlock_cause;
            entry.max_fault_clk_delta = pfx.max_fault_clk_delta;
            entry.min_observed_sdf_um = pfx.min_observed_sdf_um;
            entry.max_motion_disp_um = pfx.max_motion_disp_um;
            entry.prev_chain_hash_sha256.assign(pfx.prev_chain_hash, 64U);
            entry.window_sha256_hex.assign(pfx.window_sha256, 64U);
            entry.chain_hash_sha256.assign(pfx.chain_hash, 64U);

            entry.iso14971_hazard_id.assign(reinterpret_cast<const char*>(cursor), pfx.hazard_id_len);
            cursor += pfx.hazard_id_len;
            entry.ecdsa_p256_sig_hex.assign(reinterpret_cast<const char*>(cursor), pfx.sig_hex_len);
            cursor += pfx.sig_hex_len;

            entry.window_frames.resize(pfx.window_frame_count);
            if (pfx.window_frame_count > 0U) {
                std::memcpy(entry.window_frames.data(), cursor,
                            static_cast<size_t>(pfx.window_frame_count) * sizeof(BlackBox524BFrame));
            }

            // Verify chain index, previous chain hash, every frame CRC-32, SHA-256 chain & ECDSA P-256 signature
            if (entry.entry_index != out_report.ledger_entries.size() ||
                entry.prev_chain_hash_sha256 != expected_prev_hash) {
                ::close(fd);
                out_report.error_reason = "WAL_HASH_CHAIN_BROKEN";
                return false;
            }
            for (const auto& wf : entry.window_frames) {
                if (!verify_frame_crc32(wf)) {
                    ::close(fd);
                    out_report.error_reason = "WAL_CHECKPOINT_FRAME_CRC32_INVALID";
                    return false;
                }
            }
            const std::string calc_win_sha = sha256_bytes_hex(
                entry.window_frames.empty() ? nullptr : entry.window_frames.data(),
                entry.window_frames.size() * sizeof(BlackBox524BFrame));
            const std::string calc_chain = compute_chain_hash_hex(
                expected_prev_hash, entry.window_frames, entry.iso14971_hazard_id);
            if (calc_win_sha != entry.window_sha256_hex || calc_chain != entry.chain_hash_sha256) {
                ::close(fd);
                out_report.error_reason = "WAL_CHECKPOINT_SHA256_MISMATCH";
                return false;
            }
            if (active_pubkey.empty() ||
                !verify_ecdsa_p256_hex(entry.chain_hash_sha256, entry.ecdsa_p256_sig_hex, active_pubkey)) {
                ::close(fd);
                out_report.error_reason = "WAL_CHECKPOINT_ECDSA_INVALID";
                return false;
            }

            expected_prev_hash = entry.chain_hash_sha256;
            out_report.tip_chain_hash_sha256 = expected_prev_hash;
            out_report.ledger_entries.push_back(std::move(entry));
        } else {
            ::close(fd);
            out_report.error_reason = "WAL_UNKNOWN_RECORD_TYPE";
            return false;
        }
    }

    ::close(fd);

    const size_t win_count = static_cast<size_t>(std::min<uint64_t>(replay_seq, kRingCapacity));
    const uint64_t start_seq = (replay_seq > kRingCapacity) ? (replay_seq - kRingCapacity) : 0ULL;
    out_report.tail_ring_frames.reserve(win_count);
    for (size_t i = 0; i < win_count; ++i) {
        out_report.tail_ring_frames.push_back(replay_ring[(start_seq + i) & (kRingCapacity - 1U)]);
    }

    if (out_report.device_pubkey_pem.empty()) {
        out_report.device_pubkey_pem = active_pubkey;
    }
    out_report.recovered_frames = replay_seq;
    out_report.recovered_checkpoints = out_report.ledger_entries.size();
    out_report.valid = true;
    out_report.error_reason = "OK";
    return true;
}

bool BlackBox524BRecorder::recover_from_wal(
    const std::string& wal_filepath,
    bool continue_appending,
    bool fsync_on_fault)
{
    disable_persistent_wal();

    std::string expected_pub;
    {
        std::lock_guard<std::mutex> lock(ledger_mutex_);
        expected_pub = pubkey_pem_;
    }

    WalRecoveryReport rep{};
    if (!recover_and_verify_wal(wal_filepath, rep, expected_pub)) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(ledger_mutex_);
        for (auto& s : slot_commit_seq_) {
            s.store(0ULL, std::memory_order_relaxed);
        }
        const uint64_t total = rep.recovered_frames;
        const size_t win_count = rep.tail_ring_frames.size();
        const uint64_t start_seq = (total >= win_count) ? (total - win_count) : 0ULL;
        for (size_t i = 0; i < win_count; ++i) {
            const uint64_t seq = start_seq + i;
            const size_t slot = static_cast<size_t>(seq & (kRingCapacity - 1U));
            ring_[slot] = rep.tail_ring_frames[i];
            slot_commit_seq_[slot].store((seq + 1ULL) << 1U, std::memory_order_release);
        }
        ticket_seq_.store(total, std::memory_order_release);
        published_seq_.store(total, std::memory_order_release);
        ledger_ = std::move(rep.ledger_entries);
    }

    if (continue_appending) {
        return enable_persistent_wal(wal_filepath, fsync_on_fault);
    }
    return true;
}

uint32_t BlackBox524BRecorder::compute_frame_crc32(const BlackBox524BFrame& frame) noexcept {
    constexpr size_t kPayloadBytes = offsetof(BlackBox524BFrame, crc32);
    static_assert(kPayloadBytes == 60, "CRC-32 must cover the first 60 bytes of BlackBox524BFrame");
    return crc32_ieee(reinterpret_cast<const uint8_t*>(&frame), kPayloadBytes);
}

bool BlackBox524BRecorder::verify_frame_crc32(const BlackBox524BFrame& frame) noexcept {
    return frame.zero_phi_guard == kZeroPhiMagic &&
           frame.crc32 == compute_frame_crc32(frame);
}

bool BlackBox524BRecorder::try_read_slot_consistent(
    size_t slot_idx,
    BlackBox524BFrame& out_frame) const noexcept
{
    if (slot_idx >= kRingCapacity) {
        return false;
    }
    for (uint32_t spin = 0; spin < 4096U; ++spin) {
        const uint64_t s1 = slot_commit_seq_[slot_idx].load(std::memory_order_acquire);
        if (s1 == 0ULL) {
            return false;
        }
        if ((s1 & 1ULL) != 0ULL) {
            std::this_thread::yield();
            continue;
        }
        const BlackBox524BFrame snap = ring_[slot_idx];
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint64_t s2 = slot_commit_seq_[slot_idx].load(std::memory_order_relaxed);
        if (s1 == s2) {
            out_frame = snap;
            return verify_frame_crc32(out_frame);
        }
    }
    return false;
}

void BlackBox524BRecorder::record_frame(BlackBox524BFrame frame) noexcept {
    const uint64_t seq = ticket_seq_.fetch_add(1ULL, std::memory_order_relaxed);
    const size_t slot = static_cast<size_t>(seq & (kRingCapacity - 1U));

    frame.frame_seq_lo = static_cast<uint32_t>(seq & 0xFFFFFFFFULL);
    frame.zero_phi_guard = kZeroPhiMagic;
    frame.crc32 = compute_frame_crc32(frame);

    // Per-slot sequence lock publication: odd = write in progress, even = committed
    slot_commit_seq_[slot].store((seq << 1U) | 1ULL, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    ring_[slot] = frame;
    std::atomic_thread_fence(std::memory_order_release);
    slot_commit_seq_[slot].store((seq + 1ULL) << 1U, std::memory_order_release);

    uint64_t cur = published_seq_.load(std::memory_order_relaxed);
    while (cur < seq + 1ULL &&
           !published_seq_.compare_exchange_weak(
               cur, seq + 1ULL, std::memory_order_release, std::memory_order_relaxed)) {
    }

    // Zero-heap stack-allocated 80-byte crash-safe POSIX O_APPEND WAL journal write
    const int fd = wal_fd_.load(std::memory_order_acquire);
    if (fd >= 0) {
        WalRecordHeader hdr{};
        hdr.magic = kWalRecordMagic;
        hdr.record_type = WAL_REC_FRAME_64B;
        hdr.flags = (frame.bar0_interlock_cause != 0U) ? 1U : 0U;
        hdr.payload_bytes = sizeof(BlackBox524BFrame);
        hdr.payload_crc32 = crc32_ieee(reinterpret_cast<const uint8_t*>(&frame), sizeof(BlackBox524BFrame));

        uint8_t pkt[sizeof(WalRecordHeader) + sizeof(BlackBox524BFrame)]{};
        static_assert(sizeof(pkt) == 80, "Frame WAL packet must be 80 bytes");
        std::memcpy(pkt, &hdr, sizeof(hdr));
        std::memcpy(pkt + sizeof(hdr), &frame, sizeof(frame));

        (void)write_all_fd(fd, pkt, sizeof(pkt));
        if (wal_fsync_on_fault_.load(std::memory_order_relaxed) &&
            (frame.bar0_interlock_cause != 0U || frame.fault_clk_delta != 0U)) {
            (void)::fsync(fd);
        }
    }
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
    const uint64_t total = published_seq_.load(std::memory_order_acquire);
    return static_cast<size_t>(std::min<uint64_t>(total, kRingCapacity));
}

std::string BlackBox524BRecorder::sign_ecdsa_p256_hex(const std::string& payload) const {
    if (hardware_keystore_) {
        std::vector<uint8_t> der_sig;
        std::string err;
        if (!hardware_keystore_->sign_payload_ecdsa_p256_der(hardware_key_label_, payload, der_sig, err)) {
            return {};
        }
        return bytes_to_hex(der_sig.data(), der_sig.size());
    }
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

    const uint64_t total = published_seq_.load(std::memory_order_acquire);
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
        const size_t slot = static_cast<size_t>((start_seq + i) & (kRingCapacity - 1U));
        BlackBox524BFrame f{};
        if (!try_read_slot_consistent(slot, f)) {
            f = ring_[slot];
        }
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

    if (entry.window_frames.empty()) {
        entry.min_observed_sdf_um = 0;
    }

    // Persist signed hash-chain checkpoint record to NVMe WAL and immediately fsync
    if (is_persistent_wal_enabled() &&
        entry.prev_chain_hash_sha256.size() == 64U &&
        entry.window_sha256_hex.size() == 64U &&
        entry.chain_hash_sha256.size() == 64U) {
        WalCheckpointPrefix pfx{};
        pfx.entry_index = entry.entry_index;
        pfx.freeze_timestamp_ns = entry.freeze_timestamp_ns;
        pfx.latched_interlock_cause = entry.latched_interlock_cause;
        pfx.max_fault_clk_delta = entry.max_fault_clk_delta;
        pfx.min_observed_sdf_um = entry.min_observed_sdf_um;
        pfx.max_motion_disp_um = entry.max_motion_disp_um;
        pfx.window_frame_count = static_cast<uint32_t>(entry.window_frames.size());
        pfx.hazard_id_len = static_cast<uint32_t>(entry.iso14971_hazard_id.size());
        pfx.sig_hex_len = static_cast<uint32_t>(entry.ecdsa_p256_sig_hex.size());
        std::memcpy(pfx.prev_chain_hash, entry.prev_chain_hash_sha256.data(), 64U);
        std::memcpy(pfx.window_sha256, entry.window_sha256_hex.data(), 64U);
        std::memcpy(pfx.chain_hash, entry.chain_hash_sha256.data(), 64U);

        const size_t frames_bytes = entry.window_frames.size() * sizeof(BlackBox524BFrame);
        const size_t total_payload =
            sizeof(pfx) + pfx.hazard_id_len + pfx.sig_hex_len + frames_bytes;
        std::vector<uint8_t> ckpt_payload(total_payload);
        uint8_t* dst = ckpt_payload.data();
        std::memcpy(dst, &pfx, sizeof(pfx));
        dst += sizeof(pfx);
        if (pfx.hazard_id_len > 0U) {
            std::memcpy(dst, entry.iso14971_hazard_id.data(), pfx.hazard_id_len);
            dst += pfx.hazard_id_len;
        }
        if (pfx.sig_hex_len > 0U) {
            std::memcpy(dst, entry.ecdsa_p256_sig_hex.data(), pfx.sig_hex_len);
            dst += pfx.sig_hex_len;
        }
        if (frames_bytes > 0U) {
            std::memcpy(dst, entry.window_frames.data(), frames_bytes);
        }
        (void)append_wal_record_raw(
            WAL_REC_CHECKPOINT,
            ckpt_payload.data(),
            static_cast<uint32_t>(ckpt_payload.size()),
            /*do_fsync=*/true);
    }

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

#ifdef SURGICAL_CORE_TEST_HOOKS
bool BlackBox524BRecorder::tamper_ledger_entry_for_audit_test(size_t entry_idx, int32_t forged_min_sdf_um) {
    std::lock_guard<std::mutex> lock(ledger_mutex_);
    if (entry_idx >= ledger_.size() || ledger_[entry_idx].window_frames.empty()) {
        return false;
    }
    ledger_[entry_idx].window_frames[0].min_sdf_um = forged_min_sdf_um;
    return true;
}
#endif

std::string BlackBox524BRecorder::synthesize_vv_certificate_json() const {
    const bool integrity_ok = verify_ledger_integrity();
    std::lock_guard<std::mutex> lock(ledger_mutex_);

    const uint64_t total_frames = published_seq_.load(std::memory_order_acquire);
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
