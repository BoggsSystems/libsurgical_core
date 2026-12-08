#pragma once

#include "enterprise_interfaces.hpp"
#include <array>
#include <filesystem>
#include <mutex>
#include <unordered_map>

namespace SurgicalCore::AdminPortal {

class EncryptedLocalStore : public IEncryptedLocalStore {
public:
    explicit EncryptedLocalStore(
        std::filesystem::path store_path = {},
        std::array<uint8_t, 32> encryption_key = {});
    ~EncryptedLocalStore() override = default;

    bool save_user(const UserAccount& user) override;
    bool get_user(const std::string& username, UserAccount& out_user) override;
    std::vector<UserAccount> list_users() override;

    bool cache_patient_worklist(const std::vector<SurgicalCore::Cockpit::PatientRecord>& patients) override;
    std::vector<SurgicalCore::Cockpit::PatientRecord> get_cached_worklist() override;

    bool save_calibration_record(const GalvoCalibrationRecord& record) override;
    std::vector<GalvoCalibrationRecord> get_calibration_history() override;

    bool save_indication_packet(const std::string& cart_id, const std::string& packet_json) override;
    bool load_indication_packet(const std::string& cart_id, std::string& out_packet_json) const override;
    bool clear_indication_packet(const std::string& cart_id) override;
    bool save_commissioned_state(const std::string& cart_id, bool commissioned) override;
    [[nodiscard]] bool is_commissioned(const std::string& cart_id) const override;

    [[nodiscard]] const std::filesystem::path& get_store_path() const noexcept {
        return store_path_;
    }

    [[nodiscard]] static std::string hash_password_pbkdf2(const std::string& password);
    [[nodiscard]] static bool verify_password_pbkdf2(
        const std::string& password,
        const std::string& encoded_hash);

private:
    mutable std::mutex mutex_;
    std::filesystem::path store_path_;
    std::array<uint8_t, 32> encryption_key_{};
    std::unordered_map<std::string, UserAccount> users_;
    std::vector<SurgicalCore::Cockpit::PatientRecord> cached_worklist_;
    std::vector<GalvoCalibrationRecord> calibration_records_;

    bool persist_encrypted_locked() const;
    bool load_encrypted_locked();
};

} // namespace SurgicalCore::AdminPortal
