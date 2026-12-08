#include "encrypted_local_store.hpp"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <openssl/crypto.h>
#include <openssl/evp.h>
#include <openssl/rand.h>
#include <sstream>
#include <unistd.h>

namespace SurgicalCore::AdminPortal {

namespace {

std::atomic<uint64_t> g_store_instance_counter{1};

constexpr char kStoreMagic[4] = {'S', 'C', 'E', 'S'};
constexpr uint32_t kStoreVersion = 1;
constexpr size_t kIvBytes = 12;
constexpr size_t kTagBytes = 16;
constexpr int kPbkdf2Iterations = 100'000;
constexpr size_t kPbkdf2SaltBytes = 16;
constexpr size_t kPbkdf2KeyBytes = 32;

std::string to_hex(const uint8_t* data, size_t len) {
    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (size_t i = 0; i < len; ++i) {
        oss << std::setw(2) << static_cast<unsigned int>(data[i]);
    }
    return oss.str();
}

bool from_hex(const std::string& hex, std::vector<uint8_t>& out) {
    if (hex.size() % 2 != 0) return false;
    out.resize(hex.size() / 2);
    for (size_t i = 0; i < out.size(); ++i) {
        unsigned int byte = 0;
        std::istringstream iss(hex.substr(i * 2, 2));
        if (!(iss >> std::hex >> byte)) return false;
        out[i] = static_cast<uint8_t>(byte);
    }
    return true;
}

template <typename T>
void append_pod(std::vector<uint8_t>& buf, const T& val) {
    const auto* ptr = reinterpret_cast<const uint8_t*>(&val);
    buf.insert(buf.end(), ptr, ptr + sizeof(T));
}

void append_string(std::vector<uint8_t>& buf, const std::string& s) {
    uint32_t len = static_cast<uint32_t>(s.size());
    append_pod(buf, len);
    buf.insert(buf.end(), s.begin(), s.end());
}

template <typename T>
bool read_pod(const std::vector<uint8_t>& buf, size_t& offset, T& val) {
    if (offset + sizeof(T) > buf.size()) return false;
    std::memcpy(&val, buf.data() + offset, sizeof(T));
    offset += sizeof(T);
    return true;
}

bool read_string(const std::vector<uint8_t>& buf, size_t& offset, std::string& s) {
    uint32_t len = 0;
    if (!read_pod(buf, offset, len)) return false;
    if (offset + len > buf.size()) return false;
    s.assign(reinterpret_cast<const char*>(buf.data() + offset), len);
    offset += len;
    return true;
}

bool write_all(int fd, const void* data, size_t bytes) {
    const auto* ptr = static_cast<const uint8_t*>(data);
    size_t written = 0;
    while (written < bytes) {
        ssize_t n = ::write(fd, ptr + written, bytes - written);
        if (n <= 0) return false;
        written += static_cast<size_t>(n);
    }
    return true;
}

bool read_file_bytes(const std::filesystem::path& path, std::vector<uint8_t>& out) {
    int fd = ::open(path.c_str(), O_RDONLY);
    if (fd < 0) return false;
    uint8_t chunk[4096];
    ssize_t n = 0;
    while ((n = ::read(fd, chunk, sizeof(chunk))) > 0) {
        out.insert(out.end(), chunk, chunk + n);
    }
    ::close(fd);
    return n == 0;
}

} // namespace

EncryptedLocalStore::EncryptedLocalStore(
    std::filesystem::path store_path,
    std::array<uint8_t, 32> encryption_key)
    : store_path_(std::move(store_path)),
      encryption_key_(encryption_key) {

    if (store_path_.empty()) {
        if (const char* env_path = std::getenv("SURGICAL_CORE_STORE_PATH");
            env_path != nullptr && env_path[0] != '\0') {
            store_path_ = env_path;
        } else {
            uint64_t inst = g_store_instance_counter.fetch_add(1, std::memory_order_relaxed);
            store_path_ = std::filesystem::temp_directory_path() /
                          ("surgical_core_store_" + std::to_string(getpid()) + "_" +
                           std::to_string(inst) + ".enc");
        }
    }

    bool key_is_zero = std::all_of(encryption_key_.begin(), encryption_key_.end(),
                                   [](uint8_t b) { return b == 0; });
    if (key_is_zero) {
        if (const char* env_hex = std::getenv("SURGICAL_CORE_STORE_KEY_HEX");
            env_hex != nullptr) {
            std::vector<uint8_t> parsed;
            if (from_hex(env_hex, parsed) && parsed.size() == 32) {
                std::copy_n(parsed.begin(), 32, encryption_key_.begin());
                key_is_zero = false;
            }
        }
        if (key_is_zero) {
            RAND_bytes(encryption_key_.data(), static_cast<int>(encryption_key_.size()));
        }
    }

    if (store_path_.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(store_path_.parent_path(), ec);
    }

    std::error_code ec;
    if (std::filesystem::exists(store_path_, ec) &&
        std::filesystem::file_size(store_path_, ec) > 0 &&
        load_encrypted_locked()) {
        return;
    }

    // Seed default administrative and clinical accounts with salted PBKDF2-HMAC-SHA256 hashes
    const std::string default_pw_hash = hash_password_pbkdf2("password");

    UserAccount admin;
    admin.username = "it_admin";
    admin.display_name = "Chief IT Administrator";
    admin.email = "admin@hospital.org";
    admin.role = UserRole::HOSPITAL_IT_ADMIN;
    admin.rfid_badge_id = "RFID_ADMIN_001";
    admin.password_hash = default_pw_hash;
    admin.is_active = true;
    admin.is_ldap_managed = false;
    users_[admin.username] = admin;

    UserAccount biomed;
    biomed.username = "biomed_service";
    biomed.display_name = "Field Biomedical Engineer";
    biomed.email = "biomed@hospital.org";
    biomed.role = UserRole::BIOMED_ENGINEER;
    biomed.rfid_badge_id = "RFID_BIOMED_771";
    biomed.password_hash = hash_password_pbkdf2("password");
    biomed.is_active = true;
    biomed.is_ldap_managed = false;
    users_[biomed.username] = biomed;

    UserAccount surgeon;
    surgeon.username = "dr_lin";
    surgeon.display_name = "Dr. Sarah Lin, MD, FACS";
    surgeon.email = "slin@hospital.org";
    surgeon.role = UserRole::ATTENDING_SURGEON;
    surgeon.rfid_badge_id = "RFID_TAG_98721A";
    surgeon.password_hash = hash_password_pbkdf2("password");
    surgeon.is_active = true;
    surgeon.is_ldap_managed = true;
    users_[surgeon.username] = surgeon;

    persist_encrypted_locked();
}

std::string EncryptedLocalStore::hash_password_pbkdf2(const std::string& password) {
    uint8_t salt[kPbkdf2SaltBytes];
    if (RAND_bytes(salt, sizeof(salt)) != 1) {
        return {};
    }

    uint8_t dk[kPbkdf2KeyBytes];
    if (PKCS5_PBKDF2_HMAC(
            password.data(), static_cast<int>(password.size()),
            salt, sizeof(salt),
            kPbkdf2Iterations,
            EVP_sha256(),
            sizeof(dk), dk) != 1) {
        return {};
    }

    std::ostringstream oss;
    oss << "$pbkdf2-sha256$" << kPbkdf2Iterations << "$"
        << to_hex(salt, sizeof(salt)) << "$"
        << to_hex(dk, sizeof(dk));
    return oss.str();
}

bool EncryptedLocalStore::verify_password_pbkdf2(
    const std::string& password,
    const std::string& encoded_hash) {
    const std::string prefix = "$pbkdf2-sha256$";
    if (encoded_hash.rfind(prefix, 0) != 0) {
        return false;
    }

    size_t pos1 = prefix.size();
    size_t pos2 = encoded_hash.find('$', pos1);
    if (pos2 == std::string::npos) return false;
    size_t pos3 = encoded_hash.find('$', pos2 + 1);
    if (pos3 == std::string::npos) return false;

    int iterations = 0;
    try {
        iterations = std::stoi(encoded_hash.substr(pos1, pos2 - pos1));
    } catch (...) {
        return false;
    }
    if (iterations <= 0) return false;

    std::vector<uint8_t> salt;
    std::vector<uint8_t> expected_dk;
    if (!from_hex(encoded_hash.substr(pos2 + 1, pos3 - pos2 - 1), salt) ||
        !from_hex(encoded_hash.substr(pos3 + 1), expected_dk) ||
        salt.empty() || expected_dk.empty()) {
        return false;
    }

    std::vector<uint8_t> derived(expected_dk.size());
    if (PKCS5_PBKDF2_HMAC(
            password.data(), static_cast<int>(password.size()),
            salt.data(), static_cast<int>(salt.size()),
            iterations,
            EVP_sha256(),
            static_cast<int>(derived.size()), derived.data()) != 1) {
        return false;
    }

    return CRYPTO_memcmp(derived.data(), expected_dk.data(), expected_dk.size()) == 0;
}

bool EncryptedLocalStore::persist_encrypted_locked() const {
    std::vector<uint8_t> plaintext;

    uint32_t user_count = static_cast<uint32_t>(users_.size());
    append_pod(plaintext, user_count);
    for (const auto& [_, u] : users_) {
        append_string(plaintext, u.username);
        append_string(plaintext, u.display_name);
        append_string(plaintext, u.email);
        uint8_t role = static_cast<uint8_t>(u.role);
        append_pod(plaintext, role);
        append_string(plaintext, u.rfid_badge_id);
        append_string(plaintext, u.password_hash);
        uint8_t active = u.is_active ? 1 : 0;
        uint8_t ldap = u.is_ldap_managed ? 1 : 0;
        append_pod(plaintext, active);
        append_pod(plaintext, ldap);
    }

    uint32_t patient_count = static_cast<uint32_t>(cached_worklist_.size());
    append_pod(plaintext, patient_count);
    for (const auto& p : cached_worklist_) {
        append_string(plaintext, p.patient_id);
        append_string(plaintext, p.full_name);
        append_string(plaintext, p.anatomical_location);
        append_string(plaintext, p.presumptive_diagnosis);
        append_pod(plaintext, p.scheduled_stages);
    }

    uint32_t cal_count = static_cast<uint32_t>(calibration_records_.size());
    append_pod(plaintext, cal_count);
    for (const auto& c : calibration_records_) {
        append_pod(plaintext, c.timestamp_ns);
        append_string(plaintext, c.technician_id);
        append_pod(plaintext, c.step_rise_time_us);
        append_pod(plaintext, c.settling_time_us);
        append_pod(plaintext, c.overshoot_percent);
        append_pod(plaintext, c.ftheta_rmse_um);
        append_pod(plaintext, c.laser_power_measured_w);
        uint8_t passed = c.is_passed ? 1 : 0;
        append_pod(plaintext, passed);
    }

    uint8_t iv[kIvBytes];
    if (RAND_bytes(iv, sizeof(iv)) != 1) {
        return false;
    }

    EVP_CIPHER_CTX* ctx = EVP_CIPHER_CTX_new();
    if (!ctx) return false;

    std::vector<uint8_t> ciphertext(plaintext.size() + 16);
    int out_len = 0;
    int final_len = 0;
    uint8_t tag[kTagBytes];

    bool ok = (EVP_EncryptInit_ex(ctx, EVP_aes_256_gcm(), nullptr, nullptr, nullptr) == 1) &&
              (EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_IVLEN, kIvBytes, nullptr) == 1) &&
              (EVP_EncryptInit_ex(ctx, nullptr, nullptr, encryption_key_.data(), iv) == 1) &&
              (plaintext.empty() ||
               EVP_EncryptUpdate(ctx, ciphertext.data(), &out_len, plaintext.data(),
                                 static_cast<int>(plaintext.size())) == 1) &&
              (EVP_EncryptFinal_ex(ctx, ciphertext.data() + out_len, &final_len) == 1) &&
              (EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_GET_TAG, kTagBytes, tag) == 1);
    EVP_CIPHER_CTX_free(ctx);

    if (!ok) return false;
    ciphertext.resize(static_cast<size_t>(out_len + final_len));

    std::filesystem::path tmp_path = store_path_;
    tmp_path += ".tmp";
    int fd = ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0) return false;

    uint32_t version = kStoreVersion;
    bool write_ok = write_all(fd, kStoreMagic, sizeof(kStoreMagic)) &&
                    write_all(fd, &version, sizeof(version)) &&
                    write_all(fd, iv, sizeof(iv)) &&
                    write_all(fd, tag, sizeof(tag)) &&
                    (ciphertext.empty() || write_all(fd, ciphertext.data(), ciphertext.size()));
    if (write_ok) {
        ::fsync(fd);
    }
    ::close(fd);

    if (!write_ok) {
        std::error_code ec;
        std::filesystem::remove(tmp_path, ec);
        return false;
    }

    std::error_code ec;
    std::filesystem::rename(tmp_path, store_path_, ec);
    return !ec;
}

bool EncryptedLocalStore::load_encrypted_locked() {
    std::vector<uint8_t> raw;
    if (!read_file_bytes(store_path_, raw)) {
        return false;
    }

    const size_t header_size = sizeof(kStoreMagic) + sizeof(uint32_t) + kIvBytes + kTagBytes;
    if (raw.size() < header_size) return false;

    if (std::memcmp(raw.data(), kStoreMagic, sizeof(kStoreMagic)) != 0) return false;
    uint32_t version = 0;
    std::memcpy(&version, raw.data() + sizeof(kStoreMagic), sizeof(version));
    if (version != kStoreVersion) return false;

    const uint8_t* iv = raw.data() + sizeof(kStoreMagic) + sizeof(version);
    const uint8_t* tag = iv + kIvBytes;
    const uint8_t* ciphertext = tag + kTagBytes;
    const size_t ct_len = raw.size() - header_size;

    EVP_CIPHER_CTX* ctx = EVP_CIPHER_CTX_new();
    if (!ctx) return false;

    std::vector<uint8_t> plaintext(ct_len);
    int out_len = 0;
    int final_len = 0;

    bool ok = (EVP_DecryptInit_ex(ctx, EVP_aes_256_gcm(), nullptr, nullptr, nullptr) == 1) &&
              (EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_IVLEN, kIvBytes, nullptr) == 1) &&
              (EVP_DecryptInit_ex(ctx, nullptr, nullptr, encryption_key_.data(), iv) == 1) &&
              (ct_len == 0 ||
               EVP_DecryptUpdate(ctx, plaintext.data(), &out_len, ciphertext,
                                 static_cast<int>(ct_len)) == 1) &&
              (EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_TAG, kTagBytes,
                                   const_cast<uint8_t*>(tag)) == 1) &&
              (EVP_DecryptFinal_ex(ctx, plaintext.data() + out_len, &final_len) == 1);
    EVP_CIPHER_CTX_free(ctx);

    if (!ok) return false;
    plaintext.resize(static_cast<size_t>(out_len + final_len));

    size_t offset = 0;
    uint32_t user_count = 0;
    if (!read_pod(plaintext, offset, user_count)) return false;

    std::unordered_map<std::string, UserAccount> loaded_users;
    for (uint32_t i = 0; i < user_count; ++i) {
        UserAccount u;
        uint8_t role = 0, active = 0, ldap = 0;
        if (!read_string(plaintext, offset, u.username) ||
            !read_string(plaintext, offset, u.display_name) ||
            !read_string(plaintext, offset, u.email) ||
            !read_pod(plaintext, offset, role) ||
            !read_string(plaintext, offset, u.rfid_badge_id) ||
            !read_string(plaintext, offset, u.password_hash) ||
            !read_pod(plaintext, offset, active) ||
            !read_pod(plaintext, offset, ldap)) {
            return false;
        }
        u.role = static_cast<UserRole>(role);
        u.is_active = (active != 0);
        u.is_ldap_managed = (ldap != 0);
        loaded_users[u.username] = std::move(u);
    }

    uint32_t patient_count = 0;
    if (!read_pod(plaintext, offset, patient_count)) return false;
    std::vector<SurgicalCore::Cockpit::PatientRecord> loaded_patients(patient_count);
    for (uint32_t i = 0; i < patient_count; ++i) {
        if (!read_string(plaintext, offset, loaded_patients[i].patient_id) ||
            !read_string(plaintext, offset, loaded_patients[i].full_name) ||
            !read_string(plaintext, offset, loaded_patients[i].anatomical_location) ||
            !read_string(plaintext, offset, loaded_patients[i].presumptive_diagnosis) ||
            !read_pod(plaintext, offset, loaded_patients[i].scheduled_stages)) {
            return false;
        }
    }

    uint32_t cal_count = 0;
    if (!read_pod(plaintext, offset, cal_count)) return false;
    std::vector<GalvoCalibrationRecord> loaded_cal(cal_count);
    for (uint32_t i = 0; i < cal_count; ++i) {
        uint8_t passed = 0;
        if (!read_pod(plaintext, offset, loaded_cal[i].timestamp_ns) ||
            !read_string(plaintext, offset, loaded_cal[i].technician_id) ||
            !read_pod(plaintext, offset, loaded_cal[i].step_rise_time_us) ||
            !read_pod(plaintext, offset, loaded_cal[i].settling_time_us) ||
            !read_pod(plaintext, offset, loaded_cal[i].overshoot_percent) ||
            !read_pod(plaintext, offset, loaded_cal[i].ftheta_rmse_um) ||
            !read_pod(plaintext, offset, loaded_cal[i].laser_power_measured_w) ||
            !read_pod(plaintext, offset, passed)) {
            return false;
        }
        loaded_cal[i].is_passed = (passed != 0);
    }

    users_ = std::move(loaded_users);
    cached_worklist_ = std::move(loaded_patients);
    calibration_records_ = std::move(loaded_cal);
    return true;
}

bool EncryptedLocalStore::save_user(const UserAccount& user) {
    std::lock_guard<std::mutex> lock(mutex_);
    users_[user.username] = user;
    return persist_encrypted_locked();
}

bool EncryptedLocalStore::get_user(const std::string& username, UserAccount& out_user) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = users_.find(username);
    if (it != users_.end()) {
        out_user = it->second;
        return true;
    }
    return false;
}

std::vector<UserAccount> EncryptedLocalStore::list_users() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<UserAccount> list;
    list.reserve(users_.size());
    for (const auto& [_, u] : users_) {
        list.push_back(u);
    }
    return list;
}

bool EncryptedLocalStore::cache_patient_worklist(const std::vector<SurgicalCore::Cockpit::PatientRecord>& patients) {
    std::lock_guard<std::mutex> lock(mutex_);
    cached_worklist_ = patients;
    return persist_encrypted_locked();
}

std::vector<SurgicalCore::Cockpit::PatientRecord> EncryptedLocalStore::get_cached_worklist() {
    std::lock_guard<std::mutex> lock(mutex_);
    return cached_worklist_;
}

bool EncryptedLocalStore::save_calibration_record(const GalvoCalibrationRecord& record) {
    std::lock_guard<std::mutex> lock(mutex_);
    calibration_records_.push_back(record);
    return persist_encrypted_locked();
}

std::vector<GalvoCalibrationRecord> EncryptedLocalStore::get_calibration_history() {
    std::lock_guard<std::mutex> lock(mutex_);
    return calibration_records_;
}

bool EncryptedLocalStore::save_indication_packet(
    const std::string& cart_id,
    const std::string& packet_json) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto path = store_path_.parent_path() / ("sces_packet_" + cart_id + ".json");
    std::ofstream out(path, std::ios::trunc);
    if (!out.is_open()) return false;
    out << packet_json;
    return out.good();
}

bool EncryptedLocalStore::load_indication_packet(
    const std::string& cart_id,
    std::string& out_packet_json) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto path = store_path_.parent_path() / ("sces_packet_" + cart_id + ".json");
    std::ifstream in(path);
    if (!in.is_open()) return false;
    std::ostringstream buf;
    buf << in.rdbuf();
    out_packet_json = buf.str();
    return !out_packet_json.empty();
}

bool EncryptedLocalStore::clear_indication_packet(const std::string& cart_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::error_code ec;
    const auto p1 = store_path_.parent_path() / ("sces_packet_" + cart_id + ".json");
    const auto p2 = store_path_.parent_path() / ("sces_commissioned_" + cart_id + ".flag");
    std::filesystem::remove(p2, ec);
    return std::filesystem::remove(p1, ec);
}

bool EncryptedLocalStore::save_commissioned_state(
    const std::string& cart_id,
    bool commissioned) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto path = store_path_.parent_path() / ("sces_commissioned_" + cart_id + ".flag");
    if (!commissioned) {
        std::error_code ec;
        std::filesystem::remove(path, ec);
        return true;
    }
    std::ofstream out(path, std::ios::trunc);
    if (!out.is_open()) return false;
    out << "COMMISSIONED=1\n";
    return out.good();
}

bool EncryptedLocalStore::is_commissioned(const std::string& cart_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto path = store_path_.parent_path() / ("sces_commissioned_" + cart_id + ".flag");
    return std::filesystem::exists(path);
}

} // namespace SurgicalCore::AdminPortal
