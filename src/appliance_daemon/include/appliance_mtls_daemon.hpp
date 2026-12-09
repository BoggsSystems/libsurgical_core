#pragma once

#include "onnx_container_guard.hpp"
#include "procedure_profile_runner.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace SurgicalCore::ApplianceDaemon {

/**
 * @brief Complete in-memory X.509v3 ECDSA P-256 PKI bundle for OpenSSL TLS 1.3 Mutual-TLS verification.
 */
struct MtlsTestPkiBundle {
    // Pinned Appliance Root CA
    std::string root_ca_cert_pem;
    std::string root_ca_privkey_pem;
    std::string root_ca_pubkey_pem;

    // Appliance Server X.509v3 Leaf Certificate (EKU=serverAuth, SAN=DNS:localhost,IP:127.0.0.1)
    std::string server_cert_pem;
    std::string server_privkey_pem;
    std::string server_pubkey_pem;

    // Authorized Technician Workstation Client X.509v3 Leaf Certificate (EKU=clientAuth)
    std::string workstation_client_cert_pem;
    std::string workstation_client_privkey_pem;
    std::string workstation_client_pubkey_pem;

    // Untrusted Rogue CA + Rogue Client Certificate (for negative mTLS & 403 rejection tests)
    std::string rogue_ca_cert_pem;
    std::string rogue_ca_privkey_pem;
    std::string rogue_client_cert_pem;
    std::string rogue_client_privkey_pem;
    std::string rogue_client_pubkey_pem;
};

class AppliancePkiGenerator {
public:
    /// Deterministically generates an OpenSSL ECDSA P-256 Root CA, Server Cert, Workstation Client Cert, and Rogue CA Client Cert.
    [[nodiscard]] static MtlsTestPkiBundle generate_test_mtls_bundle();

    /// Returns $SURGICAL_MTLS_PKI_DIR if set and non-empty, otherwise $HOME/.surgical_core/mtls_pki.
    [[nodiscard]] static std::string default_shared_pki_directory();

    /**
     * @brief Atomically bootstraps or loads the 5 shared mTLS PEM files in `pki_dir`:
     *   - root_ca_cert.pem
     *   - server_cert.pem
     *   - server_privkey.pem             (chmod 0600)
     *   - workstation_client_cert.pem
     *   - workstation_client_privkey.pem (chmod 0600)
     *
     * Uses an exclusive POSIX flock + `.tmp.<pid>` + `rename()` so concurrent startup with
     * `surgical_admin_workstation` is 100% race-free.
     */
    static bool ensure_shared_pki_directory(
        const std::string& pki_dir,
        MtlsTestPkiBundle& out_bundle,
        std::string& out_error);

    /// Computes lowercase 64-hex-character SHA-256 DER fingerprint of a PEM X.509 certificate.
    [[nodiscard]] static std::string compute_x509_sha256_fingerprint_hex(const std::string& cert_pem);

    /// Extracts Subject Common Name (CN) from a PEM X.509 certificate.
    [[nodiscard]] static std::string extract_x509_common_name(const std::string& cert_pem);
};

struct ApplianceDaemonConfig {
    std::string bind_address{"127.0.0.1"};
    uint16_t    port{8443}; // Pass 0 to bind an ephemeral OS-assigned port -> bound_port()
    std::string root_ca_cert_pem;
    std::string server_cert_pem;
    std::string server_privkey_pem;
    AI::ExecutionTargetMode target_mode{AI::ExecutionTargetMode::VIRTUAL_HIL};
    bool enforce_profile_root_ca_signature{true};
};

struct MtlsAuditRecord {
    uint64_t    timestamp_ns{0};
    std::string client_cn;
    std::string client_cert_sha256;
    std::string tls_version;
    std::string method;
    std::string path;
    int         http_status{0};
    std::string detail;
};

struct ApplianceHttpResponse {
    bool        transport_ok{false};
    int         status_code{0};
    std::string body;
    std::string tls_version;
    std::string server_cert_sha256;
    std::string error_message;
};

struct LiveApplianceState {
    std::string event;              // "DEPLOYED", "DEPLOYED_AND_ARMED", "ARMED", "DISARMED", "STEPPED", "SAF01_TRIPPED"
    bool        profile_deployed{false};
    bool        armed{false};
    bool        saf01_latched{false};
    std::string profile_id;
    std::string indication_id;
    std::string display_name;
    std::string modality_label;
    uint32_t    active_phy{0};
    std::string active_phy_driver{"unconfigured"};
    uint32_t    safety_floor_um{150};
    uint32_t    max_motion_um{80};
    int32_t     last_min_sdf_um{0};
    uint64_t    ticks_executed{0};
    std::string onnx_sha256;
    std::string client_cn;
    std::string client_cert_sha256;
    std::string tls_version;
    std::string raw_profile_json;
};

/**
 * @brief Real POSIX TCP + OpenSSL TLS 1.3 Mutual-TLS (`:8443`) Surgical Appliance Daemon.
 *
 * Enforces `TLS1_3_VERSION` and `SSL_VERIFY_PEER | SSL_VERIFY_FAIL_IF_NO_PEER_CERT` against
 * the pinned Root-CA PEM, extracts client X.509 `CN` & `SHA-256` fingerprint for audit trails,
 * guards profile deployment via `OnnxContainerGuard`, executes deterministic closed-loop ticks
 * on `ProcedureProfileRunner`, and exports signed Zero-PHI `BlackBox524BRecorder` certificates.
 */
class ApplianceMtlsDaemon {
public:
    using StateChangeCallback = std::function<void(const LiveApplianceState&)>;

    explicit ApplianceMtlsDaemon(ApplianceDaemonConfig config);
    ~ApplianceMtlsDaemon();

    ApplianceMtlsDaemon(const ApplianceMtlsDaemon&) = delete;
    ApplianceMtlsDaemon& operator=(const ApplianceMtlsDaemon&) = delete;

    void set_state_change_callback(StateChangeCallback cb);
    [[nodiscard]] LiveApplianceState current_state() const;

    bool start(std::string& out_error);
    void stop() noexcept;

    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint64_t rejected_tls_handshakes() const noexcept {
        return rejected_handshakes_.load(std::memory_order_acquire);
    }
    [[nodiscard]] std::vector<MtlsAuditRecord> audit_log() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    ApplianceDaemonConfig config_;
    std::atomic<bool>     running_{false};
    std::atomic<bool>     stop_requested_{false};
    std::atomic<int>      listen_fd_{-1};
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<uint64_t> rejected_handshakes_{0};
    std::thread           accept_thread_;

    void accept_loop();
    void handle_client_connection(int client_fd);
};

struct ApplianceMtlsClientConfig {
    std::string host{"127.0.0.1"};
    uint16_t    port{8443};
    std::string root_ca_cert_pem;
    std::string client_cert_pem;
    std::string client_privkey_pem;
    int         timeout_ms{3000};
};

/**
 * @brief Matching OpenSSL TLS 1.3 Mutual-TLS Client for `:8443` Appliance Control & Profile Deployment.
 */
class ApplianceMtlsClient {
public:
    explicit ApplianceMtlsClient(ApplianceMtlsClientConfig config);

    [[nodiscard]] ApplianceHttpResponse request(
        const std::string& method,
        const std::string& path,
        const std::string& json_body = "") const;

    [[nodiscard]] ApplianceHttpResponse get_health() const;
    [[nodiscard]] ApplianceHttpResponse deploy_profile(const std::string& profile_packet_json) const;
    [[nodiscard]] ApplianceHttpResponse deploy_and_arm(const std::string& profile_packet_json) const;
    [[nodiscard]] ApplianceHttpResponse arm() const;
    [[nodiscard]] ApplianceHttpResponse step(uint32_t ticks = 1) const;
    [[nodiscard]] ApplianceHttpResponse disarm() const;
    [[nodiscard]] ApplianceHttpResponse get_blackbox_certificate() const;

private:
    ApplianceMtlsClientConfig config_;
};

} // namespace SurgicalCore::ApplianceDaemon
