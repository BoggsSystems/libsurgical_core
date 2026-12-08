#include "fda_audit_logger.hpp"

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <netinet/in.h>
#include <openssl/bio.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/ssl.h>
#include <sstream>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace SurgicalCore::AdminPortal {

namespace {

std::atomic<uint64_t> g_ledger_instance_counter{1};

std::string json_escape(const std::string& input) {
    std::ostringstream oss;
    for (unsigned char c : input) {
        switch (c) {
            case '"':  oss << "\\\""; break;
            case '\\': oss << "\\\\"; break;
            case '\b': oss << "\\b";  break;
            case '\f': oss << "\\f";  break;
            case '\n': oss << "\\n";  break;
            case '\r': oss << "\\r";  break;
            case '\t': oss << "\\t";  break;
            default:
                if (c < 0x20) {
                    oss << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                        << static_cast<int>(c) << std::dec;
                } else {
                    oss << static_cast<char>(c);
                }
                break;
        }
    }
    return oss.str();
}

bool extract_json_uint64(const std::string& line, const std::string& key, uint64_t& out) {
    std::string pattern = "\"" + key + "\":";
    auto pos = line.find(pattern);
    if (pos == std::string::npos) return false;
    pos += pattern.size();
    while (pos < line.size() && (line[pos] == ' ' || line[pos] == '\t')) ++pos;
    size_t end = pos;
    while (end < line.size() && std::isdigit(static_cast<unsigned char>(line[end]))) ++end;
    if (end == pos) return false;
    out = std::stoull(line.substr(pos, end - pos));
    return true;
}

bool extract_json_string(const std::string& line, const std::string& key, std::string& out) {
    std::string pattern = "\"" + key + "\":\"";
    auto pos = line.find(pattern);
    if (pos == std::string::npos) return false;
    pos += pattern.size();
    std::string result;
    while (pos < line.size()) {
        char c = line[pos++];
        if (c == '"') {
            out = std::move(result);
            return true;
        }
        if (c == '\\' && pos < line.size()) {
            char esc = line[pos++];
            switch (esc) {
                case '"':  result.push_back('"');  break;
                case '\\': result.push_back('\\'); break;
                case 'b':  result.push_back('\b'); break;
                case 'f':  result.push_back('\f'); break;
                case 'n':  result.push_back('\n'); break;
                case 'r':  result.push_back('\r'); break;
                case 't':  result.push_back('\t'); break;
                default:   result.push_back(esc);  break;
            }
        } else {
            result.push_back(c);
        }
    }
    return false;
}

std::string serialize_entry_jsonl(const AuditLogEntry& entry) {
    std::ostringstream oss;
    oss << "{"
        << "\"entry_id\":" << entry.entry_id << ","
        << "\"timestamp_ns\":" << entry.timestamp_ns << ","
        << "\"operator_id\":\"" << json_escape(entry.operator_id) << "\","
        << "\"operator_role\":" << static_cast<unsigned int>(entry.operator_role) << ","
        << "\"action_type\":\"" << json_escape(entry.action_type) << "\","
        << "\"details\":\"" << json_escape(entry.details) << "\","
        << "\"prev_hash_sha256\":\"" << json_escape(entry.prev_hash_sha256) << "\","
        << "\"record_hash_sha256\":\"" << json_escape(entry.record_hash_sha256) << "\""
        << "}\n";
    return oss.str();
}

bool deserialize_entry_jsonl(const std::string& line, AuditLogEntry& entry) {
    uint64_t role_val = 0;
    if (!extract_json_uint64(line, "entry_id", entry.entry_id)) return false;
    if (!extract_json_uint64(line, "timestamp_ns", entry.timestamp_ns)) return false;
    if (!extract_json_string(line, "operator_id", entry.operator_id)) return false;
    if (!extract_json_uint64(line, "operator_role", role_val)) return false;
    if (!extract_json_string(line, "action_type", entry.action_type)) return false;
    if (!extract_json_string(line, "details", entry.details)) return false;
    if (!extract_json_string(line, "prev_hash_sha256", entry.prev_hash_sha256)) return false;
    if (!extract_json_string(line, "record_hash_sha256", entry.record_hash_sha256)) return false;
    entry.operator_role = static_cast<UserRole>(role_val);
    return true;
}

} // namespace

FDAAuditLogger::FDAAuditLogger(
    std::filesystem::path ledger_path,
    AtnaSyslogConfig syslog_config)
    : ledger_path_(std::move(ledger_path)),
      syslog_config_(std::move(syslog_config)) {

    // Generate ECDSA P-256 signing keypair for 21 CFR Part 11 audit certificates
    if (EVP_PKEY* pkey = EVP_EC_gen("P-256")) {
        BIO* priv_bio = BIO_new(BIO_s_mem());
        BIO* pub_bio = BIO_new(BIO_s_mem());
        if (priv_bio && pub_bio &&
            PEM_write_bio_PrivateKey(priv_bio, pkey, nullptr, nullptr, 0, nullptr, nullptr) == 1 &&
            PEM_write_bio_PUBKEY(pub_bio, pkey) == 1) {
            BUF_MEM* priv_mem = nullptr;
            BUF_MEM* pub_mem = nullptr;
            BIO_get_mem_ptr(priv_bio, &priv_mem);
            BIO_get_mem_ptr(pub_bio, &pub_mem);
            signing_private_pem_.assign(priv_mem->data, priv_mem->length);
            signing_public_pem_.assign(pub_mem->data, pub_mem->length);
        }
        if (priv_bio) BIO_free(priv_bio);
        if (pub_bio) BIO_free(pub_bio);
        EVP_PKEY_free(pkey);
    }

    if (ledger_path_.empty()) {
        if (const char* env_path = std::getenv("SURGICAL_CORE_AUDIT_LOG_PATH");
            env_path != nullptr && env_path[0] != '\0') {
            ledger_path_ = env_path;
        } else {
            uint64_t inst = g_ledger_instance_counter.fetch_add(1, std::memory_order_relaxed);
            ledger_path_ = std::filesystem::temp_directory_path() /
                           ("surgical_core_audit_" + std::to_string(getpid()) + "_" +
                            std::to_string(inst) + ".jsonl");
        }
    }

    if (ledger_path_.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(ledger_path_.parent_path(), ec);
    }

    std::error_code ec;
    if (std::filesystem::exists(ledger_path_, ec) &&
        std::filesystem::file_size(ledger_path_, ec) > 0 &&
        load_ledger_from_disk() &&
        !entries_.empty()) {
        next_id_ = entries_.back().entry_id + 1;
        return;
    }

    // Genesis Block
    AuditLogEntry genesis;
    genesis.entry_id = 0;
    genesis.timestamp_ns = 0;
    genesis.operator_id = "SYSTEM_INITIALIZATION";
    genesis.operator_role = UserRole::HOSPITAL_IT_ADMIN;
    genesis.action_type = "GENESIS_INITIALIZE_AUDIT_TRAIL";
    genesis.details = "SurgicalCore Workstation Cryptographic Ledger Initialized";
    genesis.prev_hash_sha256 = "0000000000000000000000000000000000000000000000000000000000000000";
    genesis.record_hash_sha256 = compute_entry_hash(genesis);
    entries_.push_back(genesis);
    append_entry_to_disk(genesis);
}

std::string FDAAuditLogger::compute_sha256(const std::string& input) {
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        return {};
    }

    unsigned char digest[EVP_MAX_MD_SIZE];
    unsigned int digest_len = 0;

    bool ok = (EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr) == 1) &&
              (EVP_DigestUpdate(ctx, input.data(), input.size()) == 1) &&
              (EVP_DigestFinal_ex(ctx, digest, &digest_len) == 1);
    EVP_MD_CTX_free(ctx);

    if (!ok) {
        return {};
    }

    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (unsigned int i = 0; i < digest_len; ++i) {
        oss << std::setw(2) << static_cast<unsigned int>(digest[i]);
    }
    return oss.str();
}

std::string FDAAuditLogger::compute_entry_hash(const AuditLogEntry& entry) const {
    std::string payload = entry.prev_hash_sha256 + "|" +
                          std::to_string(entry.entry_id) + "|" +
                          std::to_string(entry.timestamp_ns) + "|" +
                          entry.operator_id + "|" +
                          user_role_to_string(entry.operator_role) + "|" +
                          entry.action_type + "|" +
                          entry.details;
    return compute_sha256(payload);
}

bool FDAAuditLogger::load_ledger_from_disk() {
    std::ifstream ifs(ledger_path_);
    if (!ifs.is_open()) {
        return false;
    }

    std::vector<AuditLogEntry> loaded;
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        AuditLogEntry entry;
        if (!deserialize_entry_jsonl(line, entry)) {
            return false;
        }
        loaded.push_back(std::move(entry));
    }
    entries_ = std::move(loaded);
    return true;
}

bool FDAAuditLogger::append_entry_to_disk(const AuditLogEntry& entry) const {
    int fd = ::open(ledger_path_.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0600);
    if (fd < 0) {
        return false;
    }

    const std::string line = serialize_entry_jsonl(entry);
    size_t total_written = 0;
    while (total_written < line.size()) {
        ssize_t n = ::write(fd, line.data() + total_written, line.size() - total_written);
        if (n <= 0) {
            ::close(fd);
            return false;
        }
        total_written += static_cast<size_t>(n);
    }
    ::fsync(fd);
    ::close(fd);
    return true;
}

bool FDAAuditLogger::dispatch_atna_syslog(const AuditLogEntry& entry) const {
    if (!syslog_config_.enabled) {
        return true;
    }

    int sock = ::socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) {
        return false;
    }

    timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 100'000; // 100 ms bounded timeout so offline environments do not stall
    ::setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(syslog_config_.port);
    if (::inet_pton(AF_INET, syslog_config_.host.c_str(), &addr.sin_addr) != 1) {
        ::close(sock);
        return false;
    }

    if (::connect(sock, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(sock);
        return false;
    }

    const std::string syslog_msg =
        "<134>1 " + std::to_string(entry.timestamp_ns) + " SurgicalCore " +
        entry.operator_id + " - - - [ATNA action=\"" + entry.action_type +
        "\" hash=\"" + entry.record_hash_sha256 + "\"] " + entry.details;

    // RFC 5425 octet-counting frame
    const std::string framed = std::to_string(syslog_msg.size()) + " " + syslog_msg;

    if (!syslog_config_.use_tls) {
        size_t sent = 0;
        bool ok = true;
        while (sent < framed.size()) {
            ssize_t n = ::send(sock, framed.data() + sent, framed.size() - sent, 0);
            if (n <= 0) {
                ok = false;
                break;
            }
            sent += static_cast<size_t>(n);
        }
        ::close(sock);
        return ok;
    }

    SSL_CTX* ctx = SSL_CTX_new(TLS_client_method());
    if (!ctx) {
        ::close(sock);
        return false;
    }

    SSL_CTX_set_min_proto_version(ctx, TLS1_3_VERSION);

    if (!syslog_config_.ca_cert_path.empty()) {
        if (SSL_CTX_load_verify_locations(ctx, syslog_config_.ca_cert_path.c_str(), nullptr) != 1) {
            SSL_CTX_free(ctx);
            ::close(sock);
            return false;
        }
        SSL_CTX_set_verify(ctx, SSL_VERIFY_PEER, nullptr);
    }

    if (!syslog_config_.client_cert_path.empty() && !syslog_config_.client_key_path.empty()) {
        if (SSL_CTX_use_certificate_chain_file(ctx, syslog_config_.client_cert_path.c_str()) != 1 ||
            SSL_CTX_use_PrivateKey_file(ctx, syslog_config_.client_key_path.c_str(), SSL_FILETYPE_PEM) != 1 ||
            SSL_CTX_check_private_key(ctx) != 1) {
            SSL_CTX_free(ctx);
            ::close(sock);
            return false;
        }
    }

    SSL* ssl = SSL_new(ctx);
    if (!ssl) {
        SSL_CTX_free(ctx);
        ::close(sock);
        return false;
    }

    SSL_set_fd(ssl, sock);
    bool ok = false;
    if (SSL_connect(ssl) == 1) {
        int written = SSL_write(ssl, framed.data(), static_cast<int>(framed.size()));
        ok = (written == static_cast<int>(framed.size()));
        SSL_shutdown(ssl);
    }

    SSL_free(ssl);
    SSL_CTX_free(ctx);
    ::close(sock);
    return ok;
}

uint64_t FDAAuditLogger::log_action(
    const std::string& operator_id,
    UserRole role,
    const std::string& action_type,
    const std::string& details) {

    AuditLogEntry entry;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        entry.entry_id = next_id_++;
        entry.timestamp_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count());
        entry.operator_id = operator_id;
        entry.operator_role = role;
        entry.action_type = action_type;
        entry.details = details;
        entry.prev_hash_sha256 = entries_.back().record_hash_sha256;
        entry.record_hash_sha256 = compute_entry_hash(entry);

        entries_.push_back(entry);
        append_entry_to_disk(entry);
    }

    dispatch_atna_syslog(entry);
    return entry.entry_id;
}

std::vector<AuditLogEntry> FDAAuditLogger::get_audit_trail() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return entries_;
}

bool FDAAuditLogger::verify_chain_integrity() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (entries_.empty()) return false;

    // Verify Genesis
    if (compute_entry_hash(entries_[0]) != entries_[0].record_hash_sha256) {
        return false;
    }

    // Verify each subsequent block links strictly to previous
    for (size_t i = 1; i < entries_.size(); ++i) {
        if (entries_[i].prev_hash_sha256 != entries_[i - 1].record_hash_sha256) {
            return false; // Broken link in hash chain!
        }
        if (compute_entry_hash(entries_[i]) != entries_[i].record_hash_sha256) {
            return false; // Record content was tampered with!
        }
    }
    return true;
}

std::string FDAAuditLogger::export_signed_certificate() const {
    bool is_verified = verify_chain_integrity();
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream body;
    body << "-----BEGIN SURGICAL CORE FDA 21 CFR PART 11 AUDIT CERTIFICATE-----\n";
    body << "Workstation UUID: SURGICAL-CORE-CART-01\n";
    body << "Total Verified Records: " << entries_.size() << "\n";
    body << "Genesis Hash: " << entries_.front().record_hash_sha256 << "\n";
    body << "Root Head Hash: " << entries_.back().record_hash_sha256 << "\n";
    body << "Merkle Chain Integrity: " << (is_verified ? "VERIFIED_TAMPER_FREE" : "INTEGRITY_COMPROMISED") << "\n";
    body << "-----END SURGICAL CORE FDA 21 CFR PART 11 AUDIT CERTIFICATE-----\n";

    const std::string payload = body.str();
    std::string sig_b64;

    if (!signing_private_pem_.empty()) {
        BIO* bio = BIO_new_mem_buf(signing_private_pem_.data(), static_cast<int>(signing_private_pem_.size()));
        EVP_PKEY* pkey = bio ? PEM_read_bio_PrivateKey(bio, nullptr, nullptr, nullptr) : nullptr;
        if (bio) BIO_free(bio);

        if (pkey) {
            EVP_MD_CTX* ctx = EVP_MD_CTX_new();
            size_t sig_len = 0;
            std::vector<uint8_t> sig;
            if (ctx &&
                EVP_DigestSignInit(ctx, nullptr, EVP_sha256(), nullptr, pkey) == 1 &&
                EVP_DigestSign(ctx, nullptr, &sig_len,
                               reinterpret_cast<const unsigned char*>(payload.data()), payload.size()) == 1) {
                sig.resize(sig_len);
                if (EVP_DigestSign(ctx, sig.data(), &sig_len,
                                   reinterpret_cast<const unsigned char*>(payload.data()), payload.size()) == 1) {
                    sig.resize(sig_len);
                    std::string b64_buf(((sig.size() + 2) / 3) * 4 + 1, '\0');
                    int b64_len = EVP_EncodeBlock(reinterpret_cast<unsigned char*>(b64_buf.data()),
                                                  sig.data(), static_cast<int>(sig.size()));
                    if (b64_len > 0) {
                        sig_b64.assign(b64_buf.data(), static_cast<size_t>(b64_len));
                    }
                }
            }
            if (ctx) EVP_MD_CTX_free(ctx);
            EVP_PKEY_free(pkey);
        }
    }

    std::ostringstream out;
    out << payload;
    if (!signing_public_pem_.empty() && !sig_b64.empty()) {
        out << signing_public_pem_;
        out << "-----BEGIN ECDSA P-256 SIGNATURE-----\n"
            << sig_b64 << "\n"
            << "-----END ECDSA P-256 SIGNATURE-----\n";
    }
    return out.str();
}

bool FDAAuditLogger::verify_signed_certificate(const std::string& certificate) {
    const std::string cert_end_marker = "-----END SURGICAL CORE FDA 21 CFR PART 11 AUDIT CERTIFICATE-----\n";
    const std::string pub_begin = "-----BEGIN PUBLIC KEY-----";
    const std::string pub_end = "-----END PUBLIC KEY-----";
    const std::string sig_begin = "-----BEGIN ECDSA P-256 SIGNATURE-----\n";
    const std::string sig_end = "\n-----END ECDSA P-256 SIGNATURE-----";

    auto cert_end_pos = certificate.find(cert_end_marker);
    auto pub_begin_pos = certificate.find(pub_begin);
    auto pub_end_pos = certificate.find(pub_end);
    auto sig_begin_pos = certificate.find(sig_begin);
    auto sig_end_pos = certificate.find(sig_end);

    if (cert_end_pos == std::string::npos ||
        pub_begin_pos == std::string::npos || pub_end_pos == std::string::npos ||
        sig_begin_pos == std::string::npos || sig_end_pos == std::string::npos) {
        return false;
    }

    const std::string payload = certificate.substr(0, cert_end_pos + cert_end_marker.size());
    const std::string pub_pem = certificate.substr(
        pub_begin_pos, (pub_end_pos + pub_end.size()) - pub_begin_pos) + "\n";
    const std::string sig_b64 = certificate.substr(
        sig_begin_pos + sig_begin.size(),
        sig_end_pos - (sig_begin_pos + sig_begin.size()));

    BIO* b64 = BIO_new(BIO_f_base64());
    BIO_set_flags(b64, BIO_FLAGS_BASE64_NO_NL);
    BIO* mem = BIO_new_mem_buf(sig_b64.data(), static_cast<int>(sig_b64.size()));
    BIO* chain = BIO_push(b64, mem);
    std::vector<uint8_t> sig(sig_b64.size());
    int decoded_len = BIO_read(chain, sig.data(), static_cast<int>(sig.size()));
    BIO_free_all(chain);
    if (decoded_len <= 0) return false;
    sig.resize(static_cast<size_t>(decoded_len));

    BIO* pub_bio = BIO_new_mem_buf(pub_pem.data(), static_cast<int>(pub_pem.size()));
    EVP_PKEY* pkey = pub_bio ? PEM_read_bio_PUBKEY(pub_bio, nullptr, nullptr, nullptr) : nullptr;
    if (pub_bio) BIO_free(pub_bio);
    if (!pkey) return false;

    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    bool ok = ctx &&
              (EVP_DigestVerifyInit(ctx, nullptr, EVP_sha256(), nullptr, pkey) == 1) &&
              (EVP_DigestVerify(ctx, sig.data(), sig.size(),
                                reinterpret_cast<const unsigned char*>(payload.data()),
                                payload.size()) == 1);
    if (ctx) EVP_MD_CTX_free(ctx);
    EVP_PKEY_free(pkey);
    return ok;
}

#ifdef SURGICAL_CORE_TEST_HOOKS
void FDAAuditLogger::tamper_with_entry_for_testing(size_t index, const std::string& corrupted_details) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (index < entries_.size()) {
        entries_[index].details = corrupted_details; // Modify content without updating hash
    }
}
#endif

} // namespace SurgicalCore::AdminPortal
