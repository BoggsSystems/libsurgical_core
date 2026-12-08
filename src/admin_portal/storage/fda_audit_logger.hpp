#pragma once

#include "enterprise_interfaces.hpp"
#include <filesystem>
#include <mutex>
#include <string>
#include <vector>

namespace SurgicalCore::AdminPortal {

struct AtnaSyslogConfig {
    std::string host{"127.0.0.1"};
    uint16_t port{6514};           // RFC 5425 TLS syslog standard port
    bool use_tls{true};            // TLS 1.3 / mTLS per HIPAA & GDPR
    std::string ca_cert_path;      // Optional CA bundle for peer verification
    std::string client_cert_path;  // Optional mTLS client certificate
    std::string client_key_path;   // Optional mTLS client private key
    bool enabled{true};
};

class FDAAuditLogger : public IFDAAuditLogger {
public:
    explicit FDAAuditLogger(
        std::filesystem::path ledger_path = {},
        AtnaSyslogConfig syslog_config = {});
    ~FDAAuditLogger() override = default;

    uint64_t log_action(
        const std::string& operator_id,
        UserRole role,
        const std::string& action_type,
        const std::string& details) override;

    [[nodiscard]] std::vector<AuditLogEntry> get_audit_trail() const override;
    [[nodiscard]] bool verify_chain_integrity() const override;
    [[nodiscard]] std::string export_signed_certificate() const override;

    [[nodiscard]] const std::filesystem::path& get_ledger_path() const noexcept {
        return ledger_path_;
    }

    [[nodiscard]] static std::string compute_sha256(const std::string& input);
    [[nodiscard]] static bool verify_signed_certificate(const std::string& certificate);

#ifdef SURGICAL_CORE_TEST_HOOKS
    // Test utility: Injects deliberate corruption into a specific entry to verify tamper detection
    void tamper_with_entry_for_testing(size_t index, const std::string& corrupted_details);
#endif

private:
    mutable std::mutex mutex_;
    std::filesystem::path ledger_path_;
    AtnaSyslogConfig syslog_config_;
    std::string signing_private_pem_;
    std::string signing_public_pem_;
    std::vector<AuditLogEntry> entries_;
    uint64_t next_id_{1};

    std::string compute_entry_hash(const AuditLogEntry& entry) const;
    bool load_ledger_from_disk();
    bool append_entry_to_disk(const AuditLogEntry& entry) const;
    bool dispatch_atna_syslog(const AuditLogEntry& entry) const;
};

} // namespace SurgicalCore::AdminPortal
