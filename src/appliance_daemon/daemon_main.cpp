#include "appliance_mtls_daemon.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

using namespace SurgicalCore::ApplianceDaemon;

namespace {

std::atomic<bool> g_shutdown_requested{false};

void signal_handler(int) noexcept {
    g_shutdown_requested.store(true, std::memory_order_release);
}

std::string load_file_string(const std::string& path) {
    std::ifstream f(path, std::ios::in | std::ios::binary);
    if (!f.is_open()) return {};
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    std::signal(SIGPIPE, SIG_IGN);

    ApplianceDaemonConfig cfg{};
    cfg.bind_address = "127.0.0.1";
    cfg.port = 8443;

    std::string ca_path;
    std::string cert_path;
    std::string key_path;
    bool self_test = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--bind" && i + 1 < argc) {
            cfg.bind_address = argv[++i];
        } else if (arg == "--port" && i + 1 < argc) {
            cfg.port = static_cast<uint16_t>(std::stoi(argv[++i]));
        } else if (arg == "--ca-cert" && i + 1 < argc) {
            ca_path = argv[++i];
        } else if (arg == "--server-cert" && i + 1 < argc) {
            cert_path = argv[++i];
        } else if (arg == "--server-key" && i + 1 < argc) {
            key_path = argv[++i];
        } else if (arg == "--physical-silicon") {
            cfg.target_mode = SurgicalCore::AI::ExecutionTargetMode::PHYSICAL_SILICON;
        } else if (arg == "--self-test") {
            self_test = true;
            cfg.port = 0;
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: surgical_appliance_daemon [--bind 127.0.0.1] [--port 8443]\n"
                      << "       [--ca-cert root_ca.pem --server-cert server.pem --server-key server.key]\n"
                      << "       [--physical-silicon] [--self-test]\n";
            return 0;
        }
    }

    MtlsTestPkiBundle ephemeral_pki{};
    if (!ca_path.empty() && !cert_path.empty() && !key_path.empty()) {
        cfg.root_ca_cert_pem = load_file_string(ca_path);
        cfg.server_cert_pem = load_file_string(cert_path);
        cfg.server_privkey_pem = load_file_string(key_path);
    } else {
        ephemeral_pki = AppliancePkiGenerator::generate_test_mtls_bundle();
        cfg.root_ca_cert_pem = ephemeral_pki.root_ca_cert_pem;
        cfg.server_cert_pem = ephemeral_pki.server_cert_pem;
        cfg.server_privkey_pem = ephemeral_pki.server_privkey_pem;
    }

    ApplianceMtlsDaemon daemon(cfg);
    std::string err;
    if (!daemon.start(err)) {
        std::cerr << "[ApplianceDaemon] Failed to start mTLS listener: " << err << "\n";
        return 1;
    }

    std::cout << "[ApplianceDaemon] OpenSSL TLS 1.3 Mutual-TLS listener active on https://"
              << cfg.bind_address << ":" << daemon.bound_port() << "\n";

    if (self_test) {
        ApplianceMtlsClientConfig ccfg{};
        ccfg.host = cfg.bind_address;
        ccfg.port = daemon.bound_port();
        ccfg.root_ca_cert_pem = ephemeral_pki.root_ca_cert_pem;
        ccfg.client_cert_pem = ephemeral_pki.workstation_client_cert_pem;
        ccfg.client_privkey_pem = ephemeral_pki.workstation_client_privkey_pem;

        ApplianceMtlsClient client(ccfg);
        const auto health = client.get_health();
        daemon.stop();
        if (!health.transport_ok || health.status_code != 200) {
            std::cerr << "[ApplianceDaemon] Self-test FAILED (" << health.error_message << ")\n";
            return 1;
        }
        std::cout << "[ApplianceDaemon] Self-test PASSED: " << health.body << "\n";
        return 0;
    }

    while (!g_shutdown_requested.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    daemon.stop();
    std::cout << "[ApplianceDaemon] Cleanly stopped.\n";
    return 0;
}
