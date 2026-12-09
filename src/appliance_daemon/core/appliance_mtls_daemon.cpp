#include "appliance_mtls_daemon.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <openssl/asn1.h>
#include <openssl/bio.h>
#include <openssl/ec.h>
#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/ssl.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>

namespace SurgicalCore::ApplianceDaemon {

namespace {

uint64_t monotonic_now_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

void ensure_sigpipe_ignored() noexcept {
    static std::once_flag once;
    std::call_once(once, []() {
        std::signal(SIGPIPE, SIG_IGN);
    });
}

void configure_socket_nosigpipe_and_timeouts(int fd, int timeout_ms) noexcept {
#ifdef SO_NOSIGPIPE
    int one = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    if (timeout_ms > 0) {
        timeval tv{};
        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = static_cast<decltype(tv.tv_usec)>((timeout_ms % 1000) * 1000);
        (void)::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        (void)::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    }
}

std::string bytes_to_hex(const uint8_t* data, size_t len) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(len * 2U);
    for (size_t i = 0; i < len; ++i) {
        out.push_back(kHex[(data[i] >> 4U) & 0x0FU]);
        out.push_back(kHex[data[i] & 0x0FU]);
    }
    return out;
}

std::string json_escape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8U);
    for (const char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20U) {
                    out += ' ';
                } else {
                    out.push_back(c);
                }
                break;
        }
    }
    return out;
}

X509* parse_x509_pem(const std::string& pem) {
    if (pem.empty()) return nullptr;
    BIO* bio = BIO_new_mem_buf(pem.data(), static_cast<int>(pem.size()));
    if (!bio) return nullptr;
    X509* cert = PEM_read_bio_X509(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    return cert;
}

EVP_PKEY* parse_privkey_pem(const std::string& pem) {
    if (pem.empty()) return nullptr;
    BIO* bio = BIO_new_mem_buf(pem.data(), static_cast<int>(pem.size()));
    if (!bio) return nullptr;
    EVP_PKEY* pkey = PEM_read_bio_PrivateKey(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    return pkey;
}

std::string x509_to_pem(X509* cert) {
    if (!cert) return {};
    BIO* bio = BIO_new(BIO_s_mem());
    if (!bio) return {};
    std::string out;
    if (PEM_write_bio_X509(bio, cert) == 1) {
        BUF_MEM* bptr = nullptr;
        BIO_get_mem_ptr(bio, &bptr);
        if (bptr && bptr->data && bptr->length > 0) {
            out.assign(bptr->data, bptr->length);
        }
    }
    BIO_free(bio);
    return out;
}

std::string x509_sha256_hex(X509* cert) {
    if (!cert) return {};
    unsigned char md[EVP_MAX_MD_SIZE]{};
    unsigned int md_len = 0;
    if (X509_digest(cert, EVP_sha256(), md, &md_len) != 1 || md_len == 0) {
        return {};
    }
    return bytes_to_hex(md, md_len);
}

std::string x509_subject_cn(X509* cert) {
    if (!cert) return {};
    const X509_NAME* subj = X509_get_subject_name(cert);
    if (!subj) return {};
    const int idx = X509_NAME_get_index_by_NID(subj, NID_commonName, -1);
    if (idx < 0) return {};
    const X509_NAME_ENTRY* entry = X509_NAME_get_entry(subj, idx);
    if (!entry) return {};
    const ASN1_STRING* data = X509_NAME_ENTRY_get_data(entry);
    if (!data) return {};
    unsigned char* utf8 = nullptr;
    const int len = ASN1_STRING_to_UTF8(&utf8, data);
    if (len <= 0 || !utf8) {
        if (utf8) OPENSSL_free(utf8);
        return {};
    }
    std::string cn(reinterpret_cast<const char*>(utf8), static_cast<size_t>(len));
    OPENSSL_free(utf8);
    return cn;
}

bool add_x509v3_ext(X509* issuer, X509* subject, int nid, const char* value) {
    X509V3_CTX ctx;
    X509V3_set_ctx_nodb(&ctx);
    X509V3_set_ctx(&ctx, issuer, subject, nullptr, nullptr, 0);
    X509_EXTENSION* ext = X509V3_EXT_conf_nid(nullptr, &ctx, nid, value);
    if (!ext) {
        return false;
    }
    const bool ok = (X509_add_ext(subject, ext, -1) == 1);
    X509_EXTENSION_free(ext);
    return ok;
}

bool issue_mtls_x509v3_cert(
    const std::string& subject_cn,
    const std::string& subject_pubkey_pem,
    X509* issuer_cert_or_null_if_self,
    const std::string& issuer_cn,
    const std::string& issuer_privkey_pem,
    uint64_t serial_num,
    bool is_ca,
    bool is_server,
    std::string& out_cert_pem,
    X509** out_retained_x509 = nullptr) {
    out_cert_pem.clear();

    BIO* pub_bio = BIO_new_mem_buf(subject_pubkey_pem.data(), static_cast<int>(subject_pubkey_pem.size()));
    if (!pub_bio) return false;
    EVP_PKEY* subj_pkey = PEM_read_bio_PUBKEY(pub_bio, nullptr, nullptr, nullptr);
    BIO_free(pub_bio);
    if (!subj_pkey) return false;

    EVP_PKEY* issuer_pkey = parse_privkey_pem(issuer_privkey_pem);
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

    bool ok = (X509_set_version(cert, 2L) == 1); // X.509v3
    if (ok) {
        ok = (ASN1_INTEGER_set_uint64(X509_get_serialNumber(cert), serial_num) == 1);
    }
    if (ok) {
        ok = (X509_gmtime_adj(X509_getm_notBefore(cert), -3600L) != nullptr) &&
             (X509_gmtime_adj(X509_getm_notAfter(cert), 31536000L * 5L) != nullptr);
    }
    if (ok) {
        ok = (X509_set_pubkey(cert, subj_pkey) == 1);
    }

    if (ok) {
        X509_NAME* subj_name = X509_NAME_new();
        ok = subj_name &&
             (X509_NAME_add_entry_by_txt(
                  subj_name, "O", MBSTRING_ASC,
                  reinterpret_cast<const unsigned char*>("SurgicalCore Medical Systems"), -1, -1, 0) == 1) &&
             (X509_NAME_add_entry_by_txt(
                  subj_name, "CN", MBSTRING_ASC,
                  reinterpret_cast<const unsigned char*>(subject_cn.c_str()), -1, -1, 0) == 1) &&
             (X509_set_subject_name(cert, subj_name) == 1);
        if (subj_name) {
            X509_NAME_free(subj_name);
        }
    }

    if (ok) {
        if (issuer_cert_or_null_if_self) {
            ok = (X509_set_issuer_name(cert, X509_get_subject_name(issuer_cert_or_null_if_self)) == 1);
        } else {
            (void)issuer_cn;
            ok = (X509_set_issuer_name(cert, X509_get_subject_name(cert)) == 1);
        }
    }

    X509* ext_issuer = issuer_cert_or_null_if_self ? issuer_cert_or_null_if_self : cert;
    if (ok) {
        if (is_ca) {
            ok = add_x509v3_ext(ext_issuer, cert, NID_basic_constraints, "critical,CA:TRUE,pathlen:1") &&
                 add_x509v3_ext(ext_issuer, cert, NID_key_usage, "critical,keyCertSign,cRLSign") &&
                 add_x509v3_ext(ext_issuer, cert, NID_subject_key_identifier, "hash");
        } else if (is_server) {
            ok = add_x509v3_ext(ext_issuer, cert, NID_basic_constraints, "critical,CA:FALSE") &&
                 add_x509v3_ext(ext_issuer, cert, NID_key_usage, "critical,digitalSignature,keyEncipherment") &&
                 add_x509v3_ext(ext_issuer, cert, NID_ext_key_usage, "serverAuth") &&
                 add_x509v3_ext(
                     ext_issuer, cert, NID_subject_alt_name,
                     "DNS:localhost,DNS:surgical-appliance.local,IP:127.0.0.1") &&
                 add_x509v3_ext(ext_issuer, cert, NID_subject_key_identifier, "hash") &&
                 add_x509v3_ext(ext_issuer, cert, NID_authority_key_identifier, "keyid:always");
        } else {
            ok = add_x509v3_ext(ext_issuer, cert, NID_basic_constraints, "critical,CA:FALSE") &&
                 add_x509v3_ext(ext_issuer, cert, NID_key_usage, "critical,digitalSignature") &&
                 add_x509v3_ext(ext_issuer, cert, NID_ext_key_usage, "clientAuth") &&
                 add_x509v3_ext(ext_issuer, cert, NID_subject_key_identifier, "hash") &&
                 add_x509v3_ext(ext_issuer, cert, NID_authority_key_identifier, "keyid:always");
        }
    }

    if (ok) {
        ok = (X509_sign(cert, issuer_pkey, EVP_sha256()) > 0);
    }
    if (ok) {
        out_cert_pem = x509_to_pem(cert);
        ok = !out_cert_pem.empty();
    }

    if (ok && out_retained_x509) {
        *out_retained_x509 = cert;
    } else {
        X509_free(cert);
    }
    EVP_PKEY_free(issuer_pkey);
    EVP_PKEY_free(subj_pkey);
    return ok;
}

// ---------------------------------------------------------------------------
// Minimal Recursive-Descent JSON Parser & Raw Object Slice Extractor
// ---------------------------------------------------------------------------
struct MiniJson {
    enum class Kind : uint8_t { Null, Bool, Number, String, Array, Object };
    Kind                            kind{Kind::Null};
    bool                            b{false};
    double                          num{0.0};
    std::string                     str;
    std::vector<MiniJson>           arr;
    std::map<std::string, MiniJson> obj;
    std::string                     raw_span;

    [[nodiscard]] const MiniJson* find(const std::string& k) const noexcept {
        if (kind != Kind::Object) return nullptr;
        const auto it = obj.find(k);
        return (it == obj.end()) ? nullptr : &it->second;
    }

    [[nodiscard]] std::string get_str(const std::string& k, const std::string& def = {}) const {
        const auto* n = find(k);
        return (n && n->kind == Kind::String) ? n->str : def;
    }

    [[nodiscard]] double get_num(const std::string& k, double def = 0.0) const noexcept {
        const auto* n = find(k);
        return (n && n->kind == Kind::Number) ? n->num : def;
    }

    [[nodiscard]] bool get_bool(const std::string& k, bool def = false) const noexcept {
        const auto* n = find(k);
        return (n && n->kind == Kind::Bool) ? n->b : def;
    }
};

class MiniJsonParser {
public:
    explicit MiniJsonParser(const std::string& s) : src_(s) {}

    bool parse(MiniJson& out) {
        skip_ws();
        if (!parse_val(out)) return false;
        skip_ws();
        return pos_ == src_.size();
    }

private:
    const std::string& src_;
    size_t pos_{0};

    void skip_ws() noexcept {
        while (pos_ < src_.size()) {
            const char c = src_[pos_];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++pos_;
            } else {
                break;
            }
        }
    }

    bool parse_val(MiniJson& out) {
        skip_ws();
        if (pos_ >= src_.size()) return false;
        const size_t start = pos_;
        const char c = src_[pos_];
        bool ok = false;
        if (c == '{') ok = parse_obj(out);
        else if (c == '[') ok = parse_arr(out);
        else if (c == '"') {
            out.kind = MiniJson::Kind::String;
            ok = parse_str(out.str);
        } else if (c == 't' && src_.compare(pos_, 4, "true") == 0) {
            out.kind = MiniJson::Kind::Bool;
            out.b = true;
            pos_ += 4;
            ok = true;
        } else if (c == 'f' && src_.compare(pos_, 5, "false") == 0) {
            out.kind = MiniJson::Kind::Bool;
            out.b = false;
            pos_ += 5;
            ok = true;
        } else if (c == 'n' && src_.compare(pos_, 4, "null") == 0) {
            out.kind = MiniJson::Kind::Null;
            pos_ += 4;
            ok = true;
        } else if (c == '-' || (c >= '0' && c <= '9')) {
            ok = parse_num(out);
        }
        if (ok) {
            out.raw_span = src_.substr(start, pos_ - start);
        }
        return ok;
    }

    bool parse_str(std::string& out) {
        if (pos_ >= src_.size() || src_[pos_] != '"') return false;
        ++pos_;
        out.clear();
        while (pos_ < src_.size()) {
            const char c = src_[pos_++];
            if (c == '"') return true;
            if (c == '\\') {
                if (pos_ >= src_.size()) return false;
                const char esc = src_[pos_++];
                switch (esc) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u':
                        if (pos_ + 4 > src_.size()) return false;
                        pos_ += 4;
                        out.push_back('?');
                        break;
                    default: return false;
                }
            } else {
                out.push_back(c);
            }
        }
        return false;
    }

    bool parse_num(MiniJson& out) {
        const size_t start = pos_;
        if (src_[pos_] == '-') ++pos_;
        if (pos_ >= src_.size() || src_[pos_] < '0' || src_[pos_] > '9') return false;
        while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        if (pos_ < src_.size() && src_[pos_] == '.') {
            ++pos_;
            if (pos_ >= src_.size() || src_[pos_] < '0' || src_[pos_] > '9') return false;
            while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
            if (pos_ >= src_.size() || src_[pos_] < '0' || src_[pos_] > '9') return false;
            while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        }
        try {
            out.kind = MiniJson::Kind::Number;
            out.num = std::stod(src_.substr(start, pos_ - start));
            return true;
        } catch (...) {
            return false;
        }
    }

    bool parse_arr(MiniJson& out) {
        ++pos_;
        out.kind = MiniJson::Kind::Array;
        out.arr.clear();
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (pos_ < src_.size()) {
            MiniJson elem;
            if (!parse_val(elem)) return false;
            out.arr.push_back(std::move(elem));
            skip_ws();
            if (pos_ < src_.size() && src_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < src_.size() && src_[pos_] == ']') {
                ++pos_;
                return true;
            }
            return false;
        }
        return false;
    }

    bool parse_obj(MiniJson& out) {
        ++pos_;
        out.kind = MiniJson::Kind::Object;
        out.obj.clear();
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (pos_ < src_.size()) {
            skip_ws();
            std::string key;
            if (!parse_str(key)) return false;
            skip_ws();
            if (pos_ >= src_.size() || src_[pos_] != ':') return false;
            ++pos_;
            MiniJson val;
            if (!parse_val(val)) return false;
            out.obj[std::move(key)] = std::move(val);
            skip_ws();
            if (pos_ < src_.size() && src_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < src_.size() && src_[pos_] == '}') {
                ++pos_;
                return true;
            }
            return false;
        }
        return false;
    }
};

std::string resolve_onnx_path_for_daemon(const std::string& onnx_uri) {
    const std::string rel = onnx_uri.empty() ? "models/micro_unet3d_64.onnx" : onnx_uri;
    const std::vector<std::string> candidates = {
        rel,
        "../" + rel,
        "../../" + rel,
#ifdef SURGICAL_CORE_ROOT_DIR_STR
        std::string(SURGICAL_CORE_ROOT_DIR_STR) + "/" + rel,
#endif
    };
    for (const auto& c : candidates) {
        if (std::filesystem::exists(c)) {
            return c;
        }
    }
    return rel;
}

const char* http_reason_phrase(int status) noexcept {
    switch (status) {
        case 200: return "OK";
        case 400: return "Bad Request";
        case 403: return "Forbidden";
        case 404: return "Not Found";
        case 405: return "Method Not Allowed";
        case 409: return "Conflict";
        default: return "Internal Server Error";
    }
}

} // namespace

// ===========================================================================
// AppliancePkiGenerator
// ===========================================================================

MtlsTestPkiBundle AppliancePkiGenerator::generate_test_mtls_bundle() {
    MtlsTestPkiBundle bundle{};

    // 1. Pinned Appliance Root CA
    X509* root_ca_x509 = nullptr;
    if (!AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(
            bundle.root_ca_privkey_pem, bundle.root_ca_pubkey_pem)) {
        return {};
    }
    if (!issue_mtls_x509v3_cert(
            "SurgicalCore Appliance Root CA",
            bundle.root_ca_pubkey_pem,
            nullptr,
            "SurgicalCore Appliance Root CA",
            bundle.root_ca_privkey_pem,
            1001ULL,
            true,
            false,
            bundle.root_ca_cert_pem,
            &root_ca_x509)) {
        return {};
    }

    // 2. Appliance Server Leaf Cert (signed by Root CA)
    if (!AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(
            bundle.server_privkey_pem, bundle.server_pubkey_pem) ||
        !issue_mtls_x509v3_cert(
            "surgical-appliance.local",
            bundle.server_pubkey_pem,
            root_ca_x509,
            "SurgicalCore Appliance Root CA",
            bundle.root_ca_privkey_pem,
            1002ULL,
            false,
            true,
            bundle.server_cert_pem)) {
        X509_free(root_ca_x509);
        return {};
    }

    // 3. Authorized Technician Workstation Client Leaf Cert (signed by Root CA)
    if (!AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(
            bundle.workstation_client_privkey_pem, bundle.workstation_client_pubkey_pem) ||
        !issue_mtls_x509v3_cert(
            "biomed-workstation-01",
            bundle.workstation_client_pubkey_pem,
            root_ca_x509,
            "SurgicalCore Appliance Root CA",
            bundle.root_ca_privkey_pem,
            1003ULL,
            false,
            false,
            bundle.workstation_client_cert_pem)) {
        X509_free(root_ca_x509);
        return {};
    }
    X509_free(root_ca_x509);

    // 4. Untrusted Rogue CA + Rogue Client Cert
    std::string rogue_ca_pub;
    X509* rogue_ca_x509 = nullptr;
    if (!AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(
            bundle.rogue_ca_privkey_pem, rogue_ca_pub) ||
        !issue_mtls_x509v3_cert(
            "Untrusted Rogue Root CA",
            rogue_ca_pub,
            nullptr,
            "Untrusted Rogue Root CA",
            bundle.rogue_ca_privkey_pem,
            9001ULL,
            true,
            false,
            bundle.rogue_ca_cert_pem,
            &rogue_ca_x509)) {
        return {};
    }

    if (!AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(
            bundle.rogue_client_privkey_pem, bundle.rogue_client_pubkey_pem) ||
        !issue_mtls_x509v3_cert(
            "rogue-untrusted-client",
            bundle.rogue_client_pubkey_pem,
            rogue_ca_x509,
            "Untrusted Rogue Root CA",
            bundle.rogue_ca_privkey_pem,
            9002ULL,
            false,
            false,
            bundle.rogue_client_cert_pem)) {
        X509_free(rogue_ca_x509);
        return {};
    }
    X509_free(rogue_ca_x509);

    return bundle;
}

std::string AppliancePkiGenerator::compute_x509_sha256_fingerprint_hex(const std::string& cert_pem) {
    X509* cert = parse_x509_pem(cert_pem);
    if (!cert) return {};
    const std::string fp = x509_sha256_hex(cert);
    X509_free(cert);
    return fp;
}

std::string AppliancePkiGenerator::extract_x509_common_name(const std::string& cert_pem) {
    X509* cert = parse_x509_pem(cert_pem);
    if (!cert) return {};
    const std::string cn = x509_subject_cn(cert);
    X509_free(cert);
    return cn;
}

std::string AppliancePkiGenerator::default_shared_pki_directory() {
    if (const char* env_dir = std::getenv("SURGICAL_MTLS_PKI_DIR")) {
        if (env_dir[0] != '\0') {
            return std::string(env_dir);
        }
    }
    if (const char* home = std::getenv("HOME")) {
        if (home[0] != '\0') {
            return std::string(home) + "/.surgical_core/mtls_pki";
        }
    }
    return "/tmp/.surgical_core/mtls_pki";
}

namespace {

std::string read_file_to_string_pki(const std::string& path) {
    std::ifstream in(path, std::ios::in | std::ios::binary);
    if (!in.is_open()) {
        return {};
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

bool extract_pubkey_from_x509_pem(const std::string& cert_pem, std::string& out_pub_pem) {
    out_pub_pem.clear();
    X509* cert = parse_x509_pem(cert_pem);
    if (!cert) {
        return false;
    }
    EVP_PKEY* pkey = X509_get_pubkey(cert);
    X509_free(cert);
    if (!pkey) {
        return false;
    }
    BIO* bio = BIO_new(BIO_s_mem());
    if (!bio) {
        EVP_PKEY_free(pkey);
        return false;
    }
    bool ok = (PEM_write_bio_PUBKEY(bio, pkey) == 1);
    if (ok) {
        BUF_MEM* mem = nullptr;
        BIO_get_mem_ptr(bio, &mem);
        if (mem && mem->data && mem->length > 0) {
            out_pub_pem.assign(mem->data, mem->length);
        } else {
            ok = false;
        }
    }
    BIO_free(bio);
    EVP_PKEY_free(pkey);
    return ok;
}

bool write_file_atomic_mode(
    const std::string& target_path,
    const std::string& content,
    mode_t mode,
    std::string& out_error) {
    const std::string tmp_path =
        target_path + ".tmp." + std::to_string(static_cast<long long>(::getpid())) + "." +
        std::to_string(monotonic_now_ns());

    const int fd = ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, mode);
    if (fd < 0) {
        out_error = "Failed to open temporary PKI file: " + tmp_path;
        return false;
    }
    (void)::fchmod(fd, mode);

    size_t written = 0;
    while (written < content.size()) {
        const ssize_t n = ::write(fd, content.data() + written, content.size() - written);
        if (n <= 0) {
            ::close(fd);
            (void)::unlink(tmp_path.c_str());
            out_error = "Failed writing temporary PKI file: " + tmp_path;
            return false;
        }
        written += static_cast<size_t>(n);
    }

    (void)::fsync(fd);
    ::close(fd);

    if (::rename(tmp_path.c_str(), target_path.c_str()) != 0) {
        (void)::unlink(tmp_path.c_str());
        out_error = "Atomic rename failed for PKI file: " + target_path;
        return false;
    }
    (void)::chmod(target_path.c_str(), mode);
    return true;
}

std::string resolve_modality_label_for_profile(const Benchmark::WorkstationProfileConfig& prof) {
    if (!prof.display_name.empty()) {
        return prof.display_name;
    }
    if (prof.profile_id.find("ultrasound") != std::string::npos ||
        prof.profile_id.find("hifu") != std::string::npos) {
        return "3D Ultrasound + HIFU";
    }
    if (prof.profile_id.find("fluorescence") != std::string::npos ||
        prof.profile_id.find("robot") != std::string::npos) {
        return "NIR Fluorescence + 6-DoF Robot";
    }
    if (prof.profile_id.find("ivus") != std::string::npos ||
        prof.profile_id.find("pulsed_field") != std::string::npos) {
        return "Rotational IVUS + ECG Pulsed-Field IRE";
    }
    if (prof.profile_id.find("oct") != std::string::npos ||
        prof.profile_id.find("laser") != std::string::npos) {
        return "OCT + Femtosecond Laser";
    }
    return prof.profile_id.empty() ? "Unprovisioned" : prof.profile_id;
}

} // namespace

bool AppliancePkiGenerator::ensure_shared_pki_directory(
    const std::string& pki_dir,
    MtlsTestPkiBundle& out_bundle,
    std::string& out_error) {
    out_error.clear();
    if (pki_dir.empty()) {
        out_error = "pki_dir must not be empty";
        return false;
    }

    std::error_code ec;
    std::filesystem::create_directories(pki_dir, ec);
    if (ec) {
        out_error = "Failed to create shared PKI directory '" + pki_dir + "': " + ec.message();
        return false;
    }
    (void)::chmod(pki_dir.c_str(), 0700);

    const std::string lock_path = pki_dir + "/.pki_bootstrap.lock";
    const int lock_fd = ::open(lock_path.c_str(), O_CREAT | O_RDWR, 0600);
    if (lock_fd < 0) {
        out_error = "Failed to open PKI bootstrap lock file: " + lock_path;
        return false;
    }
    if (::flock(lock_fd, LOCK_EX) != 0) {
        ::close(lock_fd);
        out_error = "Failed to acquire exclusive flock on PKI bootstrap lock: " + lock_path;
        return false;
    }

    struct FlockGuard {
        int fd;
        ~FlockGuard() {
            if (fd >= 0) {
                (void)::flock(fd, LOCK_UN);
                ::close(fd);
            }
        }
    } lock_guard{lock_fd};

    const std::string p_root_ca    = pki_dir + "/root_ca_cert.pem";
    const std::string p_srv_cert   = pki_dir + "/server_cert.pem";
    const std::string p_srv_key    = pki_dir + "/server_privkey.pem";
    const std::string p_cli_cert   = pki_dir + "/workstation_client_cert.pem";
    const std::string p_cli_key    = pki_dir + "/workstation_client_privkey.pem";

    const std::string ex_root_ca  = read_file_to_string_pki(p_root_ca);
    const std::string ex_srv_cert = read_file_to_string_pki(p_srv_cert);
    const std::string ex_srv_key  = read_file_to_string_pki(p_srv_key);
    const std::string ex_cli_cert = read_file_to_string_pki(p_cli_cert);
    const std::string ex_cli_key  = read_file_to_string_pki(p_cli_key);

    if (!ex_root_ca.empty() && !ex_srv_cert.empty() && !ex_srv_key.empty() &&
        !ex_cli_cert.empty() && !ex_cli_key.empty()) {
        std::string srv_pub;
        std::string cli_pub;
        std::string ca_pub;
        const bool chain_valid =
            AI::OnnxContainerGuard::verify_x509_cert_signed_by_authority(
                ex_srv_cert, ex_root_ca, &srv_pub) &&
            AI::OnnxContainerGuard::verify_x509_cert_signed_by_authority(
                ex_cli_cert, ex_root_ca, &cli_pub) &&
            extract_pubkey_from_x509_pem(ex_root_ca, ca_pub);
        EVP_PKEY* sk = parse_privkey_pem(ex_srv_key);
        EVP_PKEY* ck = parse_privkey_pem(ex_cli_key);
        const bool keys_valid = (sk != nullptr) && (ck != nullptr);
        if (sk) EVP_PKEY_free(sk);
        if (ck) EVP_PKEY_free(ck);

        if (chain_valid && keys_valid) {
            (void)::chmod(p_srv_key.c_str(), 0600);
            (void)::chmod(p_cli_key.c_str(), 0600);
            out_bundle = MtlsTestPkiBundle{};
            out_bundle.root_ca_cert_pem               = ex_root_ca;
            out_bundle.root_ca_pubkey_pem             = ca_pub;
            out_bundle.server_cert_pem                = ex_srv_cert;
            out_bundle.server_privkey_pem             = ex_srv_key;
            out_bundle.server_pubkey_pem              = srv_pub;
            out_bundle.workstation_client_cert_pem    = ex_cli_cert;
            out_bundle.workstation_client_privkey_pem = ex_cli_key;
            out_bundle.workstation_client_pubkey_pem  = cli_pub;
            return true;
        }
    }

    MtlsTestPkiBundle generated = generate_test_mtls_bundle();
    if (generated.root_ca_cert_pem.empty() ||
        generated.server_cert_pem.empty() ||
        generated.server_privkey_pem.empty() ||
        generated.workstation_client_cert_pem.empty() ||
        generated.workstation_client_privkey_pem.empty()) {
        out_error = "OpenSSL ECDSA P-256 PKI bundle generation failed";
        return false;
    }

    if (!write_file_atomic_mode(p_root_ca, generated.root_ca_cert_pem, 0644, out_error) ||
        !write_file_atomic_mode(p_srv_cert, generated.server_cert_pem, 0644, out_error) ||
        !write_file_atomic_mode(p_srv_key, generated.server_privkey_pem, 0600, out_error) ||
        !write_file_atomic_mode(p_cli_cert, generated.workstation_client_cert_pem, 0644, out_error) ||
        !write_file_atomic_mode(p_cli_key, generated.workstation_client_privkey_pem, 0600, out_error)) {
        return false;
    }

    out_bundle = std::move(generated);
    return true;
}

// ===========================================================================
// ApplianceMtlsDaemon
// ===========================================================================

struct ApplianceMtlsDaemon::Impl {
    SSL_CTX* ssl_ctx{nullptr};

    mutable std::mutex state_mutex;
    std::unique_ptr<Benchmark::ProcedureProfileRunner> runner;
    bool        profile_deployed{false};
    bool        armed{false};
    bool        saf01_latched{false};
    uint64_t    ticks_executed{0};
    double      cumulative_loop_ms{0.0};
    double      last_onnx_ms{0.0};
    int32_t     last_min_sdf_um{0};
    uint32_t    stale_slot_mask{0};
    std::string last_client_cn;
    std::string last_client_sha256;
    std::string last_tls_version;
    std::string last_raw_profile_json;

    mutable std::mutex callback_mutex;
    StateChangeCallback state_callback;

    mutable std::mutex audit_mutex;
    std::vector<MtlsAuditRecord> audit_records;

    [[nodiscard]] LiveApplianceState snapshot_locked(const std::string& event_name) const {
        LiveApplianceState st{};
        st.event              = event_name;
        st.profile_deployed   = profile_deployed;
        st.armed              = armed;
        st.saf01_latched      = saf01_latched;
        st.last_min_sdf_um    = last_min_sdf_um;
        st.ticks_executed     = ticks_executed;
        st.client_cn          = last_client_cn;
        st.client_cert_sha256 = last_client_sha256;
        st.tls_version        = last_tls_version;
        st.raw_profile_json   = last_raw_profile_json;

        if (profile_deployed && runner) {
            const auto& prof      = runner->profile();
            st.profile_id         = prof.profile_id;
            st.indication_id      = prof.indication_id;
            st.display_name       = prof.display_name;
            st.modality_label     = resolve_modality_label_for_profile(prof);
            st.safety_floor_um    = prof.fpga_bar0_safety.min_sdf_floor_um;
            st.max_motion_um      = prof.fpga_bar0_safety.max_motion_um;
            st.onnx_sha256        = prof.ai_container.onnx_sha256;
            if (!prof.actuator_phys.empty()) {
                st.active_phy        = prof.actuator_phys.front().phy_id;
                st.active_phy_driver = prof.actuator_phys.front().driver_id;
            }
        }
        return st;
    }

    ~Impl() {
        if (ssl_ctx) {
            SSL_CTX_free(ssl_ctx);
            ssl_ctx = nullptr;
        }
    }

    void record_audit(
        const std::string& client_cn,
        const std::string& client_sha256,
        const std::string& tls_ver,
        const std::string& method,
        const std::string& path,
        int status,
        const std::string& detail) {
        std::lock_guard<std::mutex> lock(audit_mutex);
        audit_records.push_back(MtlsAuditRecord{
            monotonic_now_ns(),
            client_cn,
            client_sha256,
            tls_ver,
            method,
            path,
            status,
            detail,
        });
    }
};

ApplianceMtlsDaemon::ApplianceMtlsDaemon(ApplianceDaemonConfig config)
    : impl_(std::make_unique<Impl>()),
      config_(std::move(config)) {
    ensure_sigpipe_ignored();
    impl_->runner = std::make_unique<Benchmark::ProcedureProfileRunner>();
}

ApplianceMtlsDaemon::~ApplianceMtlsDaemon() {
    stop();
}

void ApplianceMtlsDaemon::set_state_change_callback(StateChangeCallback cb) {
    std::lock_guard<std::mutex> lock(impl_->callback_mutex);
    impl_->state_callback = std::move(cb);
}

LiveApplianceState ApplianceMtlsDaemon::current_state() const {
    std::lock_guard<std::mutex> lock(impl_->state_mutex);
    return impl_->snapshot_locked("SNAPSHOT");
}

bool ApplianceMtlsDaemon::start(std::string& out_error) {
    if (running_.load(std::memory_order_acquire)) {
        out_error = "ApplianceMtlsDaemon already running";
        return false;
    }
    ensure_sigpipe_ignored();

    if (config_.root_ca_cert_pem.empty() ||
        config_.server_cert_pem.empty() ||
        config_.server_privkey_pem.empty()) {
        out_error = "Missing Root-CA, Server X.509 cert, or Server private key PEM";
        return false;
    }

    SSL_CTX* ctx = SSL_CTX_new(TLS_server_method());
    if (!ctx) {
        out_error = "Failed to allocate OpenSSL TLS_server_method SSL_CTX";
        return false;
    }

    // Enforce strict TLS 1.3 only + full mutual-TLS handshake on every connection
    if (SSL_CTX_set_min_proto_version(ctx, TLS1_3_VERSION) != 1 ||
        SSL_CTX_set_max_proto_version(ctx, TLS1_3_VERSION) != 1) {
        SSL_CTX_free(ctx);
        out_error = "Failed to enforce TLS 1.3 protocol floor/ceiling on SSL_CTX";
        return false;
    }
    SSL_CTX_set_options(ctx, SSL_OP_NO_TICKET);
    SSL_CTX_set_session_cache_mode(ctx, SSL_SESS_CACHE_OFF);

    X509* server_x509 = parse_x509_pem(config_.server_cert_pem);
    EVP_PKEY* server_pkey = parse_privkey_pem(config_.server_privkey_pem);
    X509* ca_x509 = parse_x509_pem(config_.root_ca_cert_pem);
    if (!server_x509 || !server_pkey || !ca_x509) {
        if (server_x509) X509_free(server_x509);
        if (server_pkey) EVP_PKEY_free(server_pkey);
        if (ca_x509) X509_free(ca_x509);
        SSL_CTX_free(ctx);
        out_error = "Failed to parse Server X.509 cert, private key, or Root-CA PEM";
        return false;
    }

    const bool cert_ok =
        (SSL_CTX_use_certificate(ctx, server_x509) == 1) &&
        (SSL_CTX_use_PrivateKey(ctx, server_pkey) == 1) &&
        (SSL_CTX_check_private_key(ctx) == 1);
    X509_free(server_x509);
    EVP_PKEY_free(server_pkey);
    if (!cert_ok) {
        X509_free(ca_x509);
        SSL_CTX_free(ctx);
        out_error = "Server certificate and private key mismatch or invalid";
        return false;
    }

    X509_STORE* store = SSL_CTX_get_cert_store(ctx);
    if (!store || X509_STORE_add_cert(store, ca_x509) != 1) {
        X509_free(ca_x509);
        SSL_CTX_free(ctx);
        out_error = "Failed to enroll pinned Root-CA into SSL_CTX X509_STORE";
        return false;
    }
    (void)SSL_CTX_add_client_CA(ctx, ca_x509);
    X509_free(ca_x509);

    SSL_CTX_set_verify(
        ctx,
        SSL_VERIFY_PEER | SSL_VERIFY_FAIL_IF_NO_PEER_CERT,
        nullptr);
    SSL_CTX_set_verify_depth(ctx, 2);

    // Bind POSIX TCP listening socket
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        SSL_CTX_free(ctx);
        out_error = "Failed to create TCP listener socket";
        return false;
    }

    int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    configure_socket_nosigpipe_and_timeouts(fd, 0);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(config_.port);
    if (::inet_pton(AF_INET, config_.bind_address.c_str(), &addr.sin_addr) != 1) {
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        SSL_CTX_free(ctx);
        out_error = "Failed to bind TCP listener on " + config_.bind_address + ":" + std::to_string(config_.port);
        return false;
    }

    sockaddr_in bound{};
    socklen_t blen = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &blen) != 0) {
        ::close(fd);
        SSL_CTX_free(ctx);
        out_error = "Failed to query bound port via getsockname";
        return false;
    }

    if (::listen(fd, 32) != 0) {
        ::close(fd);
        SSL_CTX_free(ctx);
        out_error = "Failed to listen on TCP socket";
        return false;
    }

    if (impl_->ssl_ctx) {
        SSL_CTX_free(impl_->ssl_ctx);
    }
    impl_->ssl_ctx = ctx;
    listen_fd_.store(fd, std::memory_order_release);
    bound_port_.store(ntohs(bound.sin_port), std::memory_order_release);
    stop_requested_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);

    accept_thread_ = std::thread(&ApplianceMtlsDaemon::accept_loop, this);
    return true;
}

void ApplianceMtlsDaemon::stop() noexcept {
    stop_requested_.store(true, std::memory_order_release);
    const int fd = listen_fd_.exchange(-1, std::memory_order_acq_rel);
    if (fd >= 0) {
        (void)::shutdown(fd, SHUT_RDWR);
        (void)::close(fd);
    }
    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }
    running_.store(false, std::memory_order_release);
    bound_port_.store(0, std::memory_order_release);
}

std::vector<MtlsAuditRecord> ApplianceMtlsDaemon::audit_log() const {
    std::lock_guard<std::mutex> lock(impl_->audit_mutex);
    return impl_->audit_records;
}

void ApplianceMtlsDaemon::accept_loop() {
    ensure_sigpipe_ignored();

    while (!stop_requested_.load(std::memory_order_acquire)) {
        const int lfd = listen_fd_.load(std::memory_order_acquire);
        if (lfd < 0) {
            break;
        }

        pollfd pfd{};
        pfd.fd = lfd;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, 50);
        if (pr <= 0) {
            continue;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            break;
        }
        if ((pfd.revents & POLLIN) == 0) {
            continue;
        }

        sockaddr_in peer_addr{};
        socklen_t peer_len = sizeof(peer_addr);
        const int cfd = ::accept(lfd, reinterpret_cast<sockaddr*>(&peer_addr), &peer_len);
        if (cfd < 0) {
            continue;
        }

        handle_client_connection(cfd);
    }
}

void ApplianceMtlsDaemon::handle_client_connection(int client_fd) {
    configure_socket_nosigpipe_and_timeouts(client_fd, 2500);

    SSL* ssl = SSL_new(impl_->ssl_ctx);
    if (!ssl) {
        ::close(client_fd);
        return;
    }
    SSL_set_fd(ssl, client_fd);

    if (SSL_accept(ssl) != 1) {
        rejected_handshakes_.fetch_add(1, std::memory_order_acq_rel);
        ERR_clear_error();
        SSL_free(ssl);
        ::close(client_fd);
        return;
    }

#if OPENSSL_VERSION_NUMBER >= 0x30000000L
    X509* peer_cert = SSL_get1_peer_certificate(ssl);
#else
    X509* peer_cert = SSL_get_peer_certificate(ssl);
#endif
    const long verify_res = SSL_get_verify_result(ssl);
    const char* proto_cstr = SSL_get_version(ssl);
    const std::string tls_ver = proto_cstr ? proto_cstr : "";

    if (!peer_cert || verify_res != X509_V_OK || tls_ver != "TLSv1.3") {
        if (peer_cert) X509_free(peer_cert);
        rejected_handshakes_.fetch_add(1, std::memory_order_acq_rel);
        ERR_clear_error();
        SSL_shutdown(ssl);
        SSL_free(ssl);
        ::close(client_fd);
        return;
    }

    const std::string client_cn = x509_subject_cn(peer_cert);
    const std::string client_sha256 = x509_sha256_hex(peer_cert);
    const std::string peer_cert_pem = x509_to_pem(peer_cert);
    X509_free(peer_cert);

    // Read HTTP/1.1 request headers + Content-Length body over mTLS
    std::string raw_req;
    raw_req.reserve(8192);
    char buf[4096];
    size_t header_end = std::string::npos;
    size_t content_len = 0;
    bool parsed_headers = false;

    while (raw_req.size() < 2U * 1024U * 1024U) {
        const int n = SSL_read(ssl, buf, sizeof(buf));
        if (n <= 0) {
            break;
        }
        raw_req.append(buf, static_cast<size_t>(n));
        if (!parsed_headers) {
            header_end = raw_req.find("\r\n\r\n");
            if (header_end != std::string::npos) {
                parsed_headers = true;
                const std::string hdrs = raw_req.substr(0, header_end);
                std::istringstream hs(hdrs);
                std::string line;
                while (std::getline(hs, line)) {
                    if (!line.empty() && line.back() == '\r') line.pop_back();
                    std::string lower = line;
                    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char ch) {
                        return static_cast<char>(std::tolower(ch));
                    });
                    if (lower.rfind("content-length:", 0) == 0) {
                        const std::string val = line.substr(15);
                        try {
                            content_len = static_cast<size_t>(std::stoull(val));
                        } catch (...) {
                            content_len = 0;
                        }
                    }
                }
            }
        }
        if (parsed_headers && raw_req.size() >= header_end + 4U + content_len) {
            break;
        }
    }

    if (!parsed_headers) {
        ERR_clear_error();
        SSL_shutdown(ssl);
        SSL_free(ssl);
        ::close(client_fd);
        return;
    }

    const std::string first_line = raw_req.substr(0, raw_req.find("\r\n"));
    std::istringstream fl(first_line);
    std::string method;
    std::string target;
    fl >> method >> target;
    const size_t qpos = target.find('?');
    const std::string path = (qpos == std::string::npos) ? target : target.substr(0, qpos);
    const std::string body = raw_req.substr(header_end + 4U, content_len);

    int resp_status = 200;
    std::string resp_json;
    std::string audit_detail = "OK";
    bool fire_state_cb = false;
    LiveApplianceState cb_state{};

    {
        std::lock_guard<std::mutex> lock(impl_->state_mutex);

        if (method == "GET" && path == "/api/v1/health") {
            const auto& prof = impl_->runner->profile();
            uint32_t active_phy = 0;
            std::string active_phy_driver = "unconfigured";
            std::string modality_label = "Unprovisioned";
            uint32_t safety_floor_um = 0;
            std::string onnx_sha256;
            if (impl_->profile_deployed) {
                modality_label = resolve_modality_label_for_profile(prof);
                safety_floor_um = prof.fpga_bar0_safety.min_sdf_floor_um;
                onnx_sha256 = prof.ai_container.onnx_sha256;
                if (!prof.actuator_phys.empty()) {
                    active_phy = prof.actuator_phys.front().phy_id;
                    active_phy_driver = prof.actuator_phys.front().driver_id;
                }
            }
            const double mean_loop_ms =
                (impl_->ticks_executed > 0)
                    ? (impl_->cumulative_loop_ms / static_cast<double>(impl_->ticks_executed))
                    : 0.0;

            std::ostringstream js;
            js << "{"
               << "\"status\":\"OK\","
               << "\"profile_id\":\"" << json_escape(impl_->profile_deployed ? prof.profile_id : "") << "\","
               << "\"modality_label\":\"" << json_escape(modality_label) << "\","
               << "\"armed\":" << (impl_->armed ? "true" : "false") << ","
               << "\"saf01_latched\":" << (impl_->saf01_latched ? "true" : "false") << ","
               << "\"active_phy\":" << active_phy << ","
               << "\"active_phy_driver\":\"" << json_escape(active_phy_driver) << "\","
               << "\"safety_floor_um\":" << safety_floor_um << ","
               << "\"onnx_sha256\":\"" << json_escape(onnx_sha256) << "\","
               << "\"ticks_executed\":" << impl_->ticks_executed << ","
               << "\"mean_loop_ms\":" << std::fixed << std::setprecision(4) << mean_loop_ms << ","
               << "\"last_min_sdf_um\":" << impl_->last_min_sdf_um << ","
               << "\"stale_slot_mask\":" << impl_->stale_slot_mask << ","
               << "\"client_cn\":\"" << json_escape(client_cn) << "\","
               << "\"client_cert_sha256\":\"" << client_sha256 << "\","
               << "\"tls_version\":\"" << json_escape(tls_ver) << "\""
               << "}";
            resp_status = 200;
            resp_json = js.str();
        } else if (method == "POST" &&
                   (path == "/api/v1/profile/deploy" || path == "/api/v1/profile/deploy_and_arm")) {
            MiniJson root;
            MiniJsonParser parser(body);
            if (!parser.parse(root) || root.kind != MiniJson::Kind::Object) {
                resp_status = 400;
                audit_detail = "INVALID_JSON";
                resp_json = "{\"status\":\"BAD_REQUEST\",\"reason\":\"Malformed JSON body\"}";
            } else {
                // Determine target mode (daemon default or explicit request override)
                AI::ExecutionTargetMode eval_mode = config_.target_mode;
                const std::string req_mode = root.get_str("execution_target_mode");
                if (req_mode == "PHYSICAL_SILICON") {
                    eval_mode = AI::ExecutionTargetMode::PHYSICAL_SILICON;
                } else if (req_mode == "VIRTUAL_HIL") {
                    eval_mode = AI::ExecutionTargetMode::VIRTUAL_HIL;
                }

                // Resolve inner WorkstationProfilePacket v2.0 JSON
                std::string resolved_profile_json;
                if (const auto* payload_node = root.find("payload")) {
                    if (payload_node->kind == MiniJson::Kind::Object) {
                        resolved_profile_json = payload_node->raw_span;
                    } else if (payload_node->kind == MiniJson::Kind::String) {
                        resolved_profile_json = payload_node->str;
                    }
                }
                if (resolved_profile_json.empty()) {
                    const std::string pjson = root.get_str("payload_json");
                    if (!pjson.empty()) {
                        resolved_profile_json = pjson;
                    }
                }
                if (resolved_profile_json.empty()) {
                    if (root.find("sensor_slots") != nullptr) {
                        resolved_profile_json = body;
                    } else {
                        const std::string pid = root.get_str("profile_id", root.get_str("indication_id"));
                        if (!pid.empty()) {
                            resolved_profile_json =
                                Benchmark::ProcedureProfileRunner::embedded_canonical_profile_json(pid);
                        }
                    }
                }

                auto candidate = std::make_unique<Benchmark::ProcedureProfileRunner>();
                std::string load_err;
                if (resolved_profile_json.empty() ||
                    !candidate->load_profile_json(resolved_profile_json, load_err)) {
                    resp_status = 403;
                    audit_detail = "PROFILE_VALIDATION_FAILED: " + load_err;
                    resp_json = "{\"status\":\"FORBIDDEN\",\"reason\":\"" +
                                json_escape("PROFILE_SCHEMA_REJECTED: " + load_err) + "\"}";
                } else {
                    // Verify Root-CA X.509 authority & ECDSA signatures if present or required
                    bool crypto_ok = true;
                    std::string crypto_reason = "OK";

                    const std::string signer_cert_pem =
                        root.get_str("signer_cert_pem", root.get_str("technician_cert_pem"));
                    const std::string raw_signer_pub =
                        root.get_str("signer_public_key_pem", root.get_str("technician_pubkey_pem"));
                    const std::string packet_sig_hex = root.get_str("signature_hex");
                    const std::string payload_sha_hex = root.get_str("payload_sha256_hex");
                    const std::string manifest_sig_hex =
                        root.get_str("ai_manifest_ecdsa_sig_hex", root.get_str("technician_ecdsa_sig_hex"));

                    const bool has_any_envelope_crypto =
                        !signer_cert_pem.empty() || !raw_signer_pub.empty() ||
                        !packet_sig_hex.empty() || !manifest_sig_hex.empty();

                    std::string certified_leaf_pub;
                    const std::string effective_cert_pem =
                        !signer_cert_pem.empty() ? signer_cert_pem : peer_cert_pem;

                    if (config_.enforce_profile_root_ca_signature) {
                        if (!AI::OnnxContainerGuard::verify_x509_cert_signed_by_authority(
                                effective_cert_pem, config_.root_ca_cert_pem, &certified_leaf_pub)) {
                            crypto_ok = false;
                            crypto_reason =
                                "UNTRUSTED_SIGNER_AUTHORITY: Signer X.509 certificate is not signed by pinned Appliance Root-CA";
                        } else if (!signer_cert_pem.empty() && !raw_signer_pub.empty()) {
                            // Ensure raw_signer_pub was not substituted for a different key than signer_cert_pem
                            X509* tmp_x = parse_x509_pem(signer_cert_pem);
                            EVP_PKEY* p1 = tmp_x ? X509_get_pubkey(tmp_x) : nullptr;
                            BIO* b2 = BIO_new_mem_buf(raw_signer_pub.data(), static_cast<int>(raw_signer_pub.size()));
                            EVP_PKEY* p2 = b2 ? PEM_read_bio_PUBKEY(b2, nullptr, nullptr, nullptr) : nullptr;
                            if (b2) BIO_free(b2);
                            const bool match = (p1 && p2 && EVP_PKEY_eq(p1, p2) == 1);
                            if (p1) EVP_PKEY_free(p1);
                            if (p2) EVP_PKEY_free(p2);
                            if (tmp_x) X509_free(tmp_x);
                            if (!match) {
                                crypto_ok = false;
                                crypto_reason =
                                    "X509_PUBKEY_MISMATCH: signer_public_key_pem does not match Root-CA signer_cert_pem";
                            }
                        } else if (signer_cert_pem.empty() && !raw_signer_pub.empty()) {
                            // Caller sent an uncertified raw public key without an X.509 certificate:
                            // verify it matches the mTLS client's Root-CA-certified public key!
                            BIO* b1 = BIO_new_mem_buf(
                                certified_leaf_pub.data(), static_cast<int>(certified_leaf_pub.size()));
                            BIO* b2 = BIO_new_mem_buf(raw_signer_pub.data(), static_cast<int>(raw_signer_pub.size()));
                            EVP_PKEY* p1 = b1 ? PEM_read_bio_PUBKEY(b1, nullptr, nullptr, nullptr) : nullptr;
                            EVP_PKEY* p2 = b2 ? PEM_read_bio_PUBKEY(b2, nullptr, nullptr, nullptr) : nullptr;
                            if (b1) BIO_free(b1);
                            if (b2) BIO_free(b2);
                            const bool match = (p1 && p2 && EVP_PKEY_eq(p1, p2) == 1);
                            if (p1) EVP_PKEY_free(p1);
                            if (p2) EVP_PKEY_free(p2);
                            if (!match) {
                                crypto_ok = false;
                                crypto_reason =
                                    "UNCERTIFIED_RAW_SIGNER_KEY: Raw signer_public_key_pem is not certified by Appliance Root-CA";
                            }
                        }
                    } else {
                        certified_leaf_pub = raw_signer_pub;
                    }

                    if (crypto_ok && has_any_envelope_crypto) {
                        if (!payload_sha_hex.empty()) {
                            const std::string actual_payload_sha =
                                AI::OnnxContainerGuard::compute_buffer_sha256_hex(
                                    reinterpret_cast<const uint8_t*>(resolved_profile_json.data()),
                                    resolved_profile_json.size());
                            if (actual_payload_sha != payload_sha_hex) {
                                crypto_ok = false;
                                crypto_reason = "PAYLOAD_SHA256_MISMATCH: Profile JSON tampered in transit";
                            }
                        }

                        if (crypto_ok && !packet_sig_hex.empty()) {
                            const std::string cart_id = root.get_str("cart_id");
                            std::string ts_str = root.get_str("issued_timestamp_ns_str");
                            if (ts_str.empty()) {
                                if (const auto* tsn = root.find("issued_timestamp_ns")) {
                                    if (tsn->kind == MiniJson::Kind::Number) {
                                        ts_str = tsn->raw_span;
                                    }
                                }
                            }
                            const std::string canonical_pipe_msg =
                                cart_id + "|" + payload_sha_hex + "|" + ts_str;
                            const std::string canonical_colon_msg =
                                cart_id + ":" + payload_sha_hex + ":" + ts_str;
                            const bool pkt_sig_ok =
                                AI::OnnxContainerGuard::verify_ecdsa_p256_sig_hex(
                                    canonical_pipe_msg, packet_sig_hex, certified_leaf_pub) ||
                                AI::OnnxContainerGuard::verify_ecdsa_p256_sig_hex(
                                    canonical_colon_msg, packet_sig_hex, certified_leaf_pub) ||
                                (!payload_sha_hex.empty() &&
                                 AI::OnnxContainerGuard::verify_ecdsa_p256_sig_hex(
                                     payload_sha_hex, packet_sig_hex, certified_leaf_pub));
                            if (!pkt_sig_ok) {
                                crypto_ok = false;
                                crypto_reason = "PACKET_ECDSA_SIGNATURE_INVALID: Failed P-256 packet verification";
                            }
                        }

                        if (crypto_ok && !manifest_sig_hex.empty()) {
                            const auto& ai_cfg = candidate->profile().ai_container;
                            const std::string manifest_msg =
                                ai_cfg.onnx_sha256 + ":" + ai_cfg.customer_liability_signoff_id;
                            if (!AI::OnnxContainerGuard::verify_ecdsa_p256_sig_hex(
                                    manifest_msg, manifest_sig_hex, certified_leaf_pub)) {
                                crypto_ok = false;
                                crypto_reason =
                                    "ONNX_MANIFEST_SIGNATURE_INVALID: Failed P-256 AI container signature verification";
                            }
                        }
                    }

                    // Validate via OnnxContainerGuard (SHA-256 + Root-CA pinning + Bright-Line Silicon Lockout)
                    if (crypto_ok) {
                        const auto& ai_cfg = candidate->profile().ai_container;
                        AI::OnnxContainerManifest manifest{};
                        manifest.onnx_path = resolve_onnx_path_for_daemon(ai_cfg.onnx_uri);
                        manifest.expected_sha256_hex = ai_cfg.onnx_sha256;
                        manifest.is_synthetic_benchmark_only = ai_cfg.is_synthetic_benchmark_only;
                        manifest.customer_signoff_id = ai_cfg.customer_liability_signoff_id;
                        manifest.technician_cert_pem = effective_cert_pem;
                        manifest.technician_pubkey_pem = certified_leaf_pub;
                        manifest.technician_ecdsa_sig_hex = manifest_sig_hex;

                        const bool prev_req_pin = AI::OnnxContainerGuard::require_pinned_authority();
                        AI::OnnxContainerGuard::enroll_trusted_signer_pubkey_pem(config_.root_ca_cert_pem);
                        AI::OnnxContainerGuard::set_require_pinned_authority(
                            config_.enforce_profile_root_ca_signature);

                        std::string guard_reason;
                        const bool guard_ok = AI::OnnxContainerGuard::validate_for_arming(
                            manifest, eval_mode, guard_reason);

                        AI::OnnxContainerGuard::set_require_pinned_authority(prev_req_pin);

                        if (!guard_ok) {
                            crypto_ok = false;
                            crypto_reason = guard_reason;
                        } else {
                            candidate->set_verified_signer_credentials(
                                effective_cert_pem, certified_leaf_pub, manifest_sig_hex);
                        }
                    }

                    if (!crypto_ok) {
                        resp_status = 403;
                        audit_detail = crypto_reason;
                        resp_json = "{\"status\":\"FORBIDDEN\",\"deployed\":false,\"reason\":\"" +
                                    json_escape(crypto_reason) + "\"}";
                    } else {
                        // Apply optional custom safety_floor_um override from outer deploy envelope
                        if (root.find("safety_floor_um") != nullptr) {
                            const double req_floor = root.get_num("safety_floor_um", 0.0);
                            if (req_floor > 0.0) {
                                candidate->set_safety_floor_um(static_cast<uint32_t>(req_floor));
                            }
                        }

                        bool want_auto_arm = (path == "/api/v1/profile/deploy_and_arm");
                        if (root.find("auto_arm") != nullptr) {
                            want_auto_arm = root.get_bool("auto_arm", want_auto_arm);
                        } else if (!resolved_profile_json.empty()) {
                            MiniJson inner_check;
                            MiniJsonParser ip(resolved_profile_json);
                            if (ip.parse(inner_check) && inner_check.kind == MiniJson::Kind::Object &&
                                inner_check.find("auto_arm") != nullptr) {
                                want_auto_arm = inner_check.get_bool("auto_arm", want_auto_arm);
                            }
                        }

                        std::string arm_err;
                        bool auto_armed_ok = true;
                        if (want_auto_arm) {
                            auto_armed_ok = candidate->configure_and_arm(arm_err);
                        }

                        if (want_auto_arm && !auto_armed_ok) {
                            resp_status = 403;
                            audit_detail = "DEPLOY_ARM_REJECTED:" + arm_err;
                            resp_json = "{\"status\":\"FORBIDDEN\",\"deployed\":false,\"armed\":false,\"reason\":\"" +
                                        json_escape(arm_err) + "\"}";
                        } else {
                            impl_->runner = std::move(candidate);
                            impl_->profile_deployed = true;
                            impl_->armed = want_auto_arm;
                            impl_->saf01_latched = false;
                            impl_->ticks_executed = 0;
                            impl_->cumulative_loop_ms = 0.0;
                            impl_->last_onnx_ms = 0.0;
                            impl_->last_min_sdf_um = 0;
                            impl_->stale_slot_mask = 0;
                            impl_->last_client_cn = client_cn;
                            impl_->last_client_sha256 = client_sha256;
                            impl_->last_tls_version = tls_ver;
                            impl_->last_raw_profile_json = resolved_profile_json;

                            const auto& prof = impl_->runner->profile();
                            const std::string modality_lbl = resolve_modality_label_for_profile(prof);
                            const uint32_t floor_um = prof.fpga_bar0_safety.min_sdf_floor_um;
                            const uint32_t act_phy = prof.actuator_phys.empty() ? 0U : prof.actuator_phys.front().phy_id;
                            const std::string act_drv = prof.actuator_phys.empty()
                                ? std::string("unconfigured")
                                : prof.actuator_phys.front().driver_id;

                            audit_detail = (impl_->armed ? "DEPLOYED_AND_ARMED:" : "DEPLOYED:") + prof.profile_id;
                            std::ostringstream js;
                            js << "{"
                               << "\"status\":\"" << (impl_->armed ? "DEPLOYED_AND_ARMED" : "DEPLOYED") << "\","
                               << "\"deployed\":true,"
                               << "\"armed\":" << (impl_->armed ? "true" : "false") << ","
                               << "\"profile_id\":\"" << json_escape(prof.profile_id) << "\","
                               << "\"indication_id\":\"" << json_escape(prof.indication_id) << "\","
                               << "\"modality_label\":\"" << json_escape(modality_lbl) << "\","
                               << "\"schema_version\":\"" << json_escape(prof.schema_version) << "\","
                               << "\"onnx_sha256\":\"" << json_escape(prof.ai_container.onnx_sha256) << "\","
                               << "\"sensor_slots\":" << prof.sensor_slots.size() << ","
                               << "\"active_phy\":" << act_phy << ","
                               << "\"active_phy_driver\":\"" << json_escape(act_drv) << "\","
                               << "\"safety_floor_um\":" << floor_um << ","
                               << "\"client_cn\":\"" << json_escape(client_cn) << "\","
                               << "\"client_cert_sha256\":\"" << client_sha256 << "\""
                               << "}";
                            resp_status = 200;
                            resp_json = js.str();

                            cb_state = impl_->snapshot_locked(impl_->armed ? "DEPLOYED_AND_ARMED" : "DEPLOYED");
                            fire_state_cb = true;
                        }
                    }
                }
            }
        } else if (method == "POST" && path == "/api/v1/control/arm") {
            if (!impl_->profile_deployed) {
                resp_status = 409;
                audit_detail = "NO_PROFILE_DEPLOYED";
                resp_json = "{\"status\":\"CONFLICT\",\"armed\":false,\"reason\":\"No profile deployed\"}";
            } else {
                std::string arm_err;
                if (!impl_->runner->configure_and_arm(arm_err)) {
                    resp_status = 403;
                    audit_detail = "ARM_REJECTED:" + arm_err;
                    resp_json = "{\"status\":\"FORBIDDEN\",\"armed\":false,\"reason\":\"" +
                                json_escape(arm_err) + "\"}";
                } else {
                    impl_->armed = true;
                    impl_->saf01_latched = false;
                    impl_->last_client_cn = client_cn;
                    impl_->last_client_sha256 = client_sha256;
                    impl_->last_tls_version = tls_ver;
                    const auto& prof = impl_->runner->profile();
                    const std::string modality_lbl = resolve_modality_label_for_profile(prof);
                    audit_detail = "ARMED:" + prof.profile_id;
                    std::ostringstream js;
                    js << "{"
                       << "\"status\":\"ARMED\","
                       << "\"armed\":true,"
                       << "\"profile_id\":\"" << json_escape(prof.profile_id) << "\","
                       << "\"modality_label\":\"" << json_escape(modality_lbl) << "\","
                       << "\"active_phy\":" << (prof.actuator_phys.empty() ? 0U : prof.actuator_phys.front().phy_id) << ","
                       << "\"safety_floor_um\":" << prof.fpga_bar0_safety.min_sdf_floor_um << ","
                       << "\"onnx_sha256\":\"" << json_escape(impl_->runner->arming_report().computed_sha256_hex) << "\","
                       << "\"client_cn\":\"" << json_escape(client_cn) << "\""
                       << "}";
                    resp_status = 200;
                    resp_json = js.str();
                    cb_state = impl_->snapshot_locked("ARMED");
                    fire_state_cb = true;
                }
            }
        } else if (method == "POST" && path == "/api/v1/control/step") {
            if (!impl_->armed) {
                resp_status = 409;
                audit_detail = "NOT_ARMED";
                resp_json = "{\"status\":\"CONFLICT\",\"reason\":\"Appliance is not armed\"}";
            } else {
                uint32_t ticks_req = 1U;
                if (!body.empty()) {
                    MiniJson step_json;
                    MiniJsonParser sp(body);
                    if (sp.parse(step_json) && step_json.kind == MiniJson::Kind::Object) {
                        const double t = step_json.get_num("ticks", 1.0);
                        if (t >= 1.0) {
                            ticks_req = std::min<uint32_t>(500U, static_cast<uint32_t>(t));
                        }
                    }
                }

                uint32_t completed = 0U;
                for (uint32_t i = 0; i < ticks_req; ++i) {
                    double loop_ms = 0.0;
                    double onnx_ms = 0.0;
                    int32_t min_sdf_um = 0;
                    const bool ok = impl_->runner->step_closed_loop_tick(&loop_ms, &onnx_ms, &min_sdf_um);
                    impl_->last_onnx_ms = onnx_ms;
                    impl_->last_min_sdf_um = min_sdf_um;
                    if (!ok) {
                        impl_->saf01_latched = true;
                        impl_->armed = false;
                        break;
                    }
                    impl_->ticks_executed += 1ULL;
                    impl_->cumulative_loop_ms += loop_ms;
                    completed += 1U;
                }

                const double mean_ms =
                    (impl_->ticks_executed > 0)
                        ? (impl_->cumulative_loop_ms / static_cast<double>(impl_->ticks_executed))
                        : 0.0;
                audit_detail = "STEPPED:" + std::to_string(completed);
                std::ostringstream js;
                js << "{"
                   << "\"status\":\"" << (impl_->saf01_latched ? "SAF01_TRIPPED" : "OK") << "\","
                   << "\"ticks_requested\":" << ticks_req << ","
                   << "\"ticks_completed\":" << completed << ","
                   << "\"ticks_executed\":" << impl_->ticks_executed << ","
                   << "\"armed\":" << (impl_->armed ? "true" : "false") << ","
                   << "\"saf01_latched\":" << (impl_->saf01_latched ? "true" : "false") << ","
                   << "\"mean_loop_ms\":" << std::fixed << std::setprecision(4) << mean_ms << ","
                   << "\"last_onnx_ms\":" << std::fixed << std::setprecision(4) << impl_->last_onnx_ms << ","
                   << "\"last_min_sdf_um\":" << impl_->last_min_sdf_um << ","
                   << "\"blackbox_frames_recorded\":" << impl_->runner->blackbox_recorder().total_frames_recorded()
                   << "}";
                resp_status = 200;
                resp_json = js.str();
                impl_->last_client_cn = client_cn;
                impl_->last_client_sha256 = client_sha256;
                impl_->last_tls_version = tls_ver;
                cb_state = impl_->snapshot_locked(impl_->saf01_latched ? "SAF01_TRIPPED" : "STEPPED");
                fire_state_cb = true;
            }
        } else if (method == "POST" && path == "/api/v1/control/disarm") {
            impl_->armed = false;
            impl_->last_client_cn = client_cn;
            impl_->last_client_sha256 = client_sha256;
            impl_->last_tls_version = tls_ver;
            audit_detail = "DISARMED";
            const auto& prof = impl_->runner->profile();
            const std::string modality_lbl = impl_->profile_deployed
                ? resolve_modality_label_for_profile(prof)
                : std::string("Unprovisioned");
            std::ostringstream js;
            js << "{"
               << "\"status\":\"DISARMED\","
               << "\"armed\":false,"
               << "\"profile_id\":\"" << json_escape(impl_->profile_deployed ? prof.profile_id : "") << "\","
               << "\"modality_label\":\"" << json_escape(modality_lbl) << "\","
               << "\"active_phy\":" << ((impl_->profile_deployed && !prof.actuator_phys.empty()) ? prof.actuator_phys.front().phy_id : 0U) << ","
               << "\"safety_floor_um\":" << (impl_->profile_deployed ? prof.fpga_bar0_safety.min_sdf_floor_um : 0U) << ","
               << "\"onnx_sha256\":\"" << json_escape(impl_->profile_deployed ? prof.ai_container.onnx_sha256 : "") << "\","
               << "\"ticks_executed\":" << impl_->ticks_executed << ","
               << "\"client_cn\":\"" << json_escape(client_cn) << "\""
               << "}";
            resp_status = 200;
            resp_json = js.str();
            cb_state = impl_->snapshot_locked("DISARMED");
            fire_state_cb = true;
        } else if (method == "GET" && path == "/api/v1/blackbox/certificate") {
            const std::string raw_cert = impl_->runner->export_vv_certificate_json();
            const auto& bb = impl_->runner->blackbox_recorder();
            const auto ledger = bb.get_ledger_snapshot();
            const std::string tip_hash =
                ledger.empty()
                    ? std::string(64U, '0')
                    : ledger.back().chain_hash_sha256;

            MiniJson cert_obj;
            MiniJsonParser cp(raw_cert);
            std::string body_sha256;
            std::string body_sig_hex;
            std::string body_raw = "{}";
            if (cp.parse(cert_obj) && cert_obj.kind == MiniJson::Kind::Object) {
                body_sha256 = cert_obj.get_str("certificate_body_sha256");
                body_sig_hex = cert_obj.get_str("certificate_ecdsa_p256_sig_hex");
                if (const auto* cb = cert_obj.find("certificate_body")) {
                    body_raw = cb->raw_span;
                }
            }

            audit_detail = "EXPORT_524B_CERT";
            std::ostringstream js;
            js << "{"
               << "\"status\":\"OK\","
               << "\"zero_phi\":true,"
               << "\"total_frames_recorded\":" << bb.total_frames_recorded() << ","
               << "\"ledger_integrity_verified\":" << (bb.verify_ledger_integrity() ? "true" : "false") << ","
               << "\"tip_chain_hash_sha256\":\"" << tip_hash << "\","
               << "\"certificate_body\":" << body_raw << ","
               << "\"certificate_body_sha256\":\"" << json_escape(body_sha256) << "\","
               << "\"certificate_ecdsa_p256_sig_hex\":\"" << json_escape(body_sig_hex) << "\","
               << "\"device_pubkey_pem\":\"" << json_escape(bb.device_public_key_pem()) << "\","
               << "\"client_cn\":\"" << json_escape(client_cn) << "\","
               << "\"client_cert_sha256\":\"" << client_sha256 << "\""
               << "}";
            resp_status = 200;
            resp_json = js.str();
        } else {
            resp_status = 404;
            audit_detail = "NOT_FOUND";
            resp_json = "{\"status\":\"NOT_FOUND\",\"path\":\"" + json_escape(path) + "\"}";
        }
    }

    impl_->record_audit(
        client_cn, client_sha256, tls_ver, method, path, resp_status, audit_detail);

    if (fire_state_cb) {
        StateChangeCallback cb_copy;
        {
            std::lock_guard<std::mutex> cb_lock(impl_->callback_mutex);
            cb_copy = impl_->state_callback;
        }
        if (cb_copy) {
            cb_copy(cb_state);
        }
    }

    std::ostringstream http_resp;
    http_resp << "HTTP/1.1 " << resp_status << " " << http_reason_phrase(resp_status) << "\r\n"
              << "Content-Type: application/json\r\n"
              << "Content-Length: " << resp_json.size() << "\r\n"
              << "X-SurgicalCore-TLS: " << tls_ver << "\r\n"
              << "Connection: close\r\n\r\n"
              << resp_json;
    const std::string wire = http_resp.str();

    size_t sent = 0;
    while (sent < wire.size()) {
        const int w = SSL_write(ssl, wire.data() + sent, static_cast<int>(wire.size() - sent));
        if (w <= 0) {
            break;
        }
        sent += static_cast<size_t>(w);
    }

    ERR_clear_error();
    SSL_shutdown(ssl);
    SSL_free(ssl);
    ::close(client_fd);
}

// ===========================================================================
// ApplianceMtlsClient
// ===========================================================================

ApplianceMtlsClient::ApplianceMtlsClient(ApplianceMtlsClientConfig config)
    : config_(std::move(config)) {
    ensure_sigpipe_ignored();
}

ApplianceHttpResponse ApplianceMtlsClient::request(
    const std::string& method,
    const std::string& path,
    const std::string& json_body) const {
    ensure_sigpipe_ignored();
    ApplianceHttpResponse out{};

    SSL_CTX* ctx = SSL_CTX_new(TLS_client_method());
    if (!ctx) {
        out.error_message = "Failed to create OpenSSL TLS_client_method SSL_CTX";
        return out;
    }

    if (SSL_CTX_set_min_proto_version(ctx, TLS1_3_VERSION) != 1 ||
        SSL_CTX_set_max_proto_version(ctx, TLS1_3_VERSION) != 1) {
        SSL_CTX_free(ctx);
        out.error_message = "Failed to enforce TLS 1.3 on client SSL_CTX";
        return out;
    }

    if (!config_.root_ca_cert_pem.empty()) {
        X509* ca_cert = parse_x509_pem(config_.root_ca_cert_pem);
        if (!ca_cert) {
            SSL_CTX_free(ctx);
            out.error_message = "Invalid client root_ca_cert_pem";
            return out;
        }
        X509_STORE* store = SSL_CTX_get_cert_store(ctx);
        if (!store || X509_STORE_add_cert(store, ca_cert) != 1) {
            X509_free(ca_cert);
            SSL_CTX_free(ctx);
            out.error_message = "Failed to add Root-CA to client X509_STORE";
            return out;
        }
        X509_free(ca_cert);
        SSL_CTX_set_verify(ctx, SSL_VERIFY_PEER, nullptr);
    }

    if (!config_.client_cert_pem.empty() && !config_.client_privkey_pem.empty()) {
        X509* cli_cert = parse_x509_pem(config_.client_cert_pem);
        EVP_PKEY* cli_key = parse_privkey_pem(config_.client_privkey_pem);
        if (!cli_cert || !cli_key ||
            SSL_CTX_use_certificate(ctx, cli_cert) != 1 ||
            SSL_CTX_use_PrivateKey(ctx, cli_key) != 1 ||
            SSL_CTX_check_private_key(ctx) != 1) {
            if (cli_cert) X509_free(cli_cert);
            if (cli_key) EVP_PKEY_free(cli_key);
            SSL_CTX_free(ctx);
            out.error_message = "Invalid client X.509 certificate or private key";
            return out;
        }
        X509_free(cli_cert);
        EVP_PKEY_free(cli_key);
    }

    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* res = nullptr;
    const std::string port_str = std::to_string(config_.port);
    if (::getaddrinfo(config_.host.c_str(), port_str.c_str(), &hints, &res) != 0 || !res) {
        SSL_CTX_free(ctx);
        out.error_message = "DNS/address resolution failed for " + config_.host;
        return out;
    }

    const int fd = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
        ::freeaddrinfo(res);
        SSL_CTX_free(ctx);
        out.error_message = "Failed to allocate client TCP socket";
        return out;
    }
    configure_socket_nosigpipe_and_timeouts(fd, config_.timeout_ms);

    if (::connect(fd, res->ai_addr, res->ai_addrlen) != 0) {
        ::freeaddrinfo(res);
        ::close(fd);
        SSL_CTX_free(ctx);
        out.error_message = "TCP connect failed to " + config_.host + ":" + port_str;
        return out;
    }
    ::freeaddrinfo(res);

    SSL* ssl = SSL_new(ctx);
    if (!ssl) {
        ::close(fd);
        SSL_CTX_free(ctx);
        out.error_message = "SSL_new failed";
        return out;
    }
    SSL_set_fd(ssl, fd);
    SSL_set_tlsext_host_name(ssl, config_.host.c_str());

    if (SSL_connect(ssl) != 1) {
        ERR_clear_error();
        SSL_free(ssl);
        ::close(fd);
        SSL_CTX_free(ctx);
        out.error_message = "TLS 1.3 mTLS handshake rejected during SSL_connect";
        return out;
    }

    if (!config_.root_ca_cert_pem.empty() && SSL_get_verify_result(ssl) != X509_V_OK) {
        ERR_clear_error();
        SSL_shutdown(ssl);
        SSL_free(ssl);
        ::close(fd);
        SSL_CTX_free(ctx);
        out.error_message = "Server X.509 certificate verification failed";
        return out;
    }

#if OPENSSL_VERSION_NUMBER >= 0x30000000L
    X509* srv_cert = SSL_get1_peer_certificate(ssl);
#else
    X509* srv_cert = SSL_get_peer_certificate(ssl);
#endif
    if (srv_cert) {
        out.server_cert_sha256 = x509_sha256_hex(srv_cert);
        X509_free(srv_cert);
    }
    const char* ver_cstr = SSL_get_version(ssl);
    out.tls_version = ver_cstr ? ver_cstr : "";

    std::ostringstream req;
    req << method << " " << path << " HTTP/1.1\r\n"
        << "Host: " << config_.host << ":" << config_.port << "\r\n"
        << "Content-Type: application/json\r\n"
        << "Content-Length: " << json_body.size() << "\r\n"
        << "Connection: close\r\n\r\n"
        << json_body;
    const std::string wire = req.str();

    bool write_failed = false;
    size_t sent = 0;
    while (sent < wire.size()) {
        const int w = SSL_write(ssl, wire.data() + sent, static_cast<int>(wire.size() - sent));
        if (w <= 0) {
            write_failed = true;
            break;
        }
        sent += static_cast<size_t>(w);
    }

    std::string raw_resp;
    bool ssl_alert_error = false;
    if (!write_failed) {
        char buf[4096];
        while (true) {
            const int n = SSL_read(ssl, buf, sizeof(buf));
            if (n > 0) {
                raw_resp.append(buf, static_cast<size_t>(n));
            } else {
                const int err = SSL_get_error(ssl, n);
                if (err == SSL_ERROR_SSL) {
                    ssl_alert_error = true;
                }
                break;
            }
        }
    }

    ERR_clear_error();
    SSL_shutdown(ssl);
    SSL_free(ssl);
    ::close(fd);
    SSL_CTX_free(ctx);

    if (write_failed || ssl_alert_error || raw_resp.empty()) {
        out.transport_ok = false;
        out.error_message = "mTLS peer rejected client certificate or closed TLS 1.3 session";
        return out;
    }

    const size_t hdr_end = raw_resp.find("\r\n\r\n");
    if (hdr_end == std::string::npos) {
        out.transport_ok = false;
        out.error_message = "Incomplete HTTP response over mTLS";
        return out;
    }

    const std::string status_line = raw_resp.substr(0, raw_resp.find("\r\n"));
    std::istringstream sl(status_line);
    std::string http_ver;
    sl >> http_ver >> out.status_code;
    out.body = raw_resp.substr(hdr_end + 4U);
    out.transport_ok = (out.status_code > 0);
    return out;
}

ApplianceHttpResponse ApplianceMtlsClient::get_health() const {
    return request("GET", "/api/v1/health");
}

ApplianceHttpResponse ApplianceMtlsClient::deploy_profile(const std::string& profile_packet_json) const {
    return request("POST", "/api/v1/profile/deploy", profile_packet_json);
}

ApplianceHttpResponse ApplianceMtlsClient::deploy_and_arm(const std::string& profile_packet_json) const {
    return request("POST", "/api/v1/profile/deploy_and_arm", profile_packet_json);
}

ApplianceHttpResponse ApplianceMtlsClient::arm() const {
    return request("POST", "/api/v1/control/arm", "{}");
}

ApplianceHttpResponse ApplianceMtlsClient::step(uint32_t ticks) const {
    return request("POST", "/api/v1/control/step", "{\"ticks\":" + std::to_string(ticks) + "}");
}

ApplianceHttpResponse ApplianceMtlsClient::disarm() const {
    return request("POST", "/api/v1/control/disarm", "{}");
}

ApplianceHttpResponse ApplianceMtlsClient::get_blackbox_certificate() const {
    return request("GET", "/api/v1/blackbox/certificate");
}

} // namespace SurgicalCore::ApplianceDaemon
