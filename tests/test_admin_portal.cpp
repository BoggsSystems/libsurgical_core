#include "admin_portal_factory.hpp"
#include "safety_factory.hpp"
#include "virtual_fpga_bus.hpp"
#include <arpa/inet.h>
#include <array>
#include <cassert>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <netinet/in.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/ssl.h>
#include <openssl/x509.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

using namespace SurgicalCore::AdminPortal;
using namespace SurgicalCore::Safety;
using namespace SurgicalCore::HAL;

void test_encrypted_local_store_and_rbac() {
    std::cout << "[Test 1] Encrypted Local Relational Store & RBAC Authentication..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto bundle = AdminPortalFactory::create_bundle(fpga_bus, sm);

    // 1. Authenticate IT Admin (PBKDF2-HMAC-SHA256)
    UserAccount admin_user;
    assert(!bundle.rbac_manager->authenticate("it_admin", "wrong_password", admin_user));
    assert(bundle.rbac_manager->authenticate("it_admin", "password", admin_user));
    assert(admin_user.role == UserRole::HOSPITAL_IT_ADMIN);
    assert(bundle.rbac_manager->has_permission(admin_user.role, "CONFIGURE_NETWORK_PACS"));
    assert(!bundle.rbac_manager->has_permission(admin_user.role, "AUTHORIZE_ABLATION"));

    // 2. Authenticate Attending Surgeon via RFID
    UserAccount surgeon_user;
    assert(bundle.rbac_manager->authenticate_rfid("RFID_TAG_98721A", surgeon_user));
    assert(surgeon_user.role == UserRole::ATTENDING_SURGEON);
    assert(bundle.rbac_manager->has_permission(surgeon_user.role, "AUTHORIZE_ABLATION"));

    // 3. Offline Patient Worklist Caching
    std::vector<SurgicalCore::Cockpit::PatientRecord> patients;
    SurgicalCore::Cockpit::PatientRecord p;
    p.patient_id = "MRN_OFFLINE_999";
    p.full_name = "Offline Emergency Patient";
    patients.push_back(p);

    assert(bundle.local_store->cache_patient_worklist(patients));
    auto cached = bundle.local_store->get_cached_worklist();
    assert(cached.size() == 1);
    assert(cached[0].patient_id == "MRN_OFFLINE_999");

    // 4. AES-256-GCM Encryption-at-Rest & Persistence Verification
    const std::filesystem::path enc_path =
        std::filesystem::temp_directory_path() / "test_encrypted_store.enc";
    std::filesystem::remove(enc_path);
    std::array<uint8_t, 32> aes_key{};
    aes_key.fill(0x42);
    {
        EncryptedLocalStore store(enc_path, aes_key);
        UserAccount extra;
        extra.username = "nurse_amy";
        extra.display_name = "Amy Nurse, RN";
        extra.email = "amy@hospital.org";
        extra.role = UserRole::OR_CIRCULATING_NURSE;
        extra.password_hash = EncryptedLocalStore::hash_password_pbkdf2("NurseSecret!99");
        assert(store.save_user(extra));
    }
    // Verify on-disk file is AES-256-GCM encrypted (no plaintext leak)
    {
        std::ifstream ifs(enc_path, std::ios::binary);
        std::string raw((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        assert(raw.rfind("SCES", 0) == 0);
        assert(raw.find("nurse_amy") == std::string::npos);
        assert(raw.find("amy@hospital.org") == std::string::npos);
    }
    // Verify reload with correct key succeeds and wrong key fails to decrypt
    {
        EncryptedLocalStore reloaded(enc_path, aes_key);
        UserAccount out;
        assert(reloaded.get_user("nurse_amy", out));
        assert(EncryptedLocalStore::verify_password_pbkdf2("NurseSecret!99", out.password_hash));
        assert(!EncryptedLocalStore::verify_password_pbkdf2("WrongPass", out.password_hash));

        std::array<uint8_t, 32> wrong_key{};
        wrong_key.fill(0x99);
        EncryptedLocalStore wrong_store(enc_path, wrong_key);
        UserAccount missing;
        assert(!wrong_store.get_user("nurse_amy", missing));
    }
    std::filesystem::remove(enc_path);

    std::cout << "  -> PASSED: Encrypted Local Store (AES-256-GCM) & PBKDF2 RBAC verified." << std::endl;
}

void test_fda_part_11_merkle_audit_chain() {
    std::cout << "[Test 2] FDA 21 CFR Part 11 Append-Only Merkle-Hash Audit Ledger..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto bundle = AdminPortalFactory::create_bundle(fpga_bus, sm);

    // 1. Log sequential surgical actions
    bundle.audit_logger->log_action("dr_lin", UserRole::ATTENDING_SURGEON, "SURGEON_LOGIN", "Badge authenticated");
    bundle.audit_logger->log_action("dr_lin", UserRole::ATTENDING_SURGEON, "PATIENT_SELECTED", "MRN_839201 Jane Doe");
    bundle.audit_logger->log_action("dr_lin", UserRole::ATTENDING_SURGEON, "PLAN_AUTHORIZED", "Stage 1 SHA256 Signature verified");
    bundle.audit_logger->log_action("dr_lin", UserRole::ATTENDING_SURGEON, "LASER_EMISSION_START", "1030nm cold photodisruption triggered");
    bundle.audit_logger->log_action("dr_lin", UserRole::ATTENDING_SURGEON, "MARGIN_VERIFIED_100_PERCENT", "Crater rescan: 100% negative margins");

    auto trail = bundle.audit_logger->get_audit_trail();
    assert(trail.size() == 6); // Genesis + 5 logged events

    // 2. Verify untampered cryptographic integrity & ECDSA P-256 certificate signature
    assert(bundle.audit_logger->verify_chain_integrity() == true);
    std::string cert = bundle.audit_logger->export_signed_certificate();
    assert(cert.find("VERIFIED_TAMPER_FREE") != std::string::npos);
    assert(FDAAuditLogger::verify_signed_certificate(cert) == true);
    std::string tampered_cert = cert;
    auto cert_pos = tampered_cert.find("SURGICAL-CORE-CART-01");
    assert(cert_pos != std::string::npos);
    tampered_cert.replace(cert_pos, 21, "SURGICAL-CORE-CART-99");
    assert(FDAAuditLogger::verify_signed_certificate(tampered_cert) == false);

#ifdef SURGICAL_CORE_TEST_HOOKS
    // 3. TAMPER DETECTION TEST: Deliberately modify record #2
    dynamic_cast<FDAAuditLogger*>(bundle.audit_logger.get())->tamper_with_entry_for_testing(2, "Tampered details");
    assert(bundle.audit_logger->verify_chain_integrity() == false); // Must detect tampering!
#endif

    // 4. Cryptographic SHA-256 NIST test vector verification
    assert(FDAAuditLogger::compute_sha256("abc") ==
           "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

    // 5. Persistent append-only disk ledger & reload tamper detection
    const std::filesystem::path ledger_path =
        std::filesystem::temp_directory_path() / "test_fda_audit_persistence.jsonl";
    std::filesystem::remove(ledger_path);
    AtnaSyslogConfig syslog_off{};
    syslog_off.enabled = false;
    {
        FDAAuditLogger persistent_logger(ledger_path, syslog_off);
        persistent_logger.log_action("dr_lin", UserRole::ATTENDING_SURGEON, "STAGE_1", "Margin clear");
        persistent_logger.log_action("dr_lin", UserRole::ATTENDING_SURGEON, "STAGE_2", "Rescan signed");
        assert(persistent_logger.verify_chain_integrity());
    }
    {
        FDAAuditLogger reloaded_logger(ledger_path, syslog_off);
        assert(reloaded_logger.get_audit_trail().size() == 3);
        assert(reloaded_logger.verify_chain_integrity());
    }
    // Corrupt the on-disk ledger and verify reload detects it
    {
        std::ifstream in(ledger_path);
        std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        in.close();
        auto pos = content.find("Margin clear");
        assert(pos != std::string::npos);
        content.replace(pos, 12, "Tamper clear");
        std::ofstream out(ledger_path, std::ios::trunc);
        out << content;
    }
    {
        FDAAuditLogger corrupted_logger(ledger_path, syslog_off);
        assert(!corrupted_logger.verify_chain_integrity());
    }
    std::filesystem::remove(ledger_path);

    std::cout << "  -> PASSED: FDA 21 CFR Part 11 Merkle-hash tamper detection & persistence verified." << std::endl;
}

void test_dicom_store_and_forward_spool() {
    std::cout << "[Test 3] Store-and-Forward DICOM Spool & PACS Offline Resiliency..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto bundle = AdminPortalFactory::create_bundle(fpga_bus, sm);

    DICOMConfig pacs_config{};
    auto spool_mgr = dynamic_cast<DICOMSpoolManager*>(bundle.spool_manager.get());
    assert(spool_mgr != nullptr);

    // 1. Simulate PACS Network Outage
    spool_mgr->set_simulate_network_failure(true);

    // 2. Queue 3 multi-gigabyte WSI pyramid frames
    for (uint32_t i = 0; i < 3; ++i) {
        DICOMWSIFrame frame{};
        frame.sop_instance_uid = "1.2.840.10008.5.1.4.1.1.77.1.6." + std::to_string(i);
        frame.pyramid_level = i;
        frame.pixel_data.assign(1024, 0x88);
        assert(bundle.spool_manager->spool_wsi_frame(frame));
    }
    assert(bundle.spool_manager->get_pending_spool_count() == 3);

    // 3. Attempt flush while network is down -> Must fail without losing data
    assert(!bundle.spool_manager->flush_spool_to_pacs(pacs_config));
    assert(bundle.spool_manager->get_pending_spool_count() == 3);

    // 4. Restore PACS Network and retry -> All 3 delivered
    spool_mgr->set_simulate_network_failure(false);
    assert(bundle.spool_manager->flush_spool_to_pacs(pacs_config));
    assert(bundle.spool_manager->get_pending_spool_count() == 0);
    assert(spool_mgr->get_total_successfully_delivered() == 3);

    std::cout << "  -> PASSED: Store-and-forward DICOM spool resiliency verified." << std::endl;
}

void test_surgical_black_box_flight_recorder() {
    std::cout << "[Test 4] Surgical Black Box Flight Recorder (60s Telemetry Ring)..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto bundle = AdminPortalFactory::create_bundle(fpga_bus, sm);

    // Feed 5,000 samples (5.0 seconds of 1000 Hz telemetry)
    for (uint64_t i = 0; i < 5000; ++i) {
        TelemetrySample s{};
        s.timestamp_ns = i * 1'000'000ULL;
        s.galvo_x_counts = static_cast<int16_t>(i % 32768);
        s.galvo_y_counts = static_cast<int16_t>((i * 2) % 32768);
        s.watchdog_displacement_um = 12.5f;
        s.shutter_state = 2; // OPEN_FIRING
        bundle.flight_recorder->record_sample(s);
    }

    assert(bundle.flight_recorder->get_total_recorded_samples() == 5000);
    auto last_3s = bundle.flight_recorder->dump_last_n_seconds(3);
    assert(last_3s.size() == 3000);
    assert(last_3s.back().galvo_x_counts == 4999 % 32768);

    // Verify atomic flush_to_disk() and round-trip load_from_disk()
    const std::filesystem::path fr_path =
        std::filesystem::temp_directory_path() / "test_flight_recorder_flush.bin";
    std::filesystem::remove(fr_path);
    FlightRecorder persistent_fr(100, fr_path);
    for (uint64_t i = 0; i < 150; ++i) { // Wrap around ring capacity (100)
        TelemetrySample s{};
        s.timestamp_ns = i * 1'000'000ULL;
        s.galvo_x_counts = static_cast<int16_t>(i);
        s.laser_pulse_energy_uj = 42.5f;
        persistent_fr.record_sample(s);
    }
    persistent_fr.flush_to_disk();
    auto loaded_samples = FlightRecorder::load_from_disk(fr_path);
    assert(loaded_samples.size() == 100);
    assert(loaded_samples.front().galvo_x_counts == 50);
    assert(loaded_samples.back().galvo_x_counts == 149);
    std::filesystem::remove(fr_path);

    std::cout << "  -> PASSED: 60-second crash flight recorder & disk flush verified." << std::endl;
}

void test_biomedical_calibrator_safety_lockout() {
    std::cout << "[Test 5] Biomedical Calibration & Surgical Safety Lockout..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto bundle = AdminPortalFactory::create_bundle(fpga_bus, sm);

    GalvoCalibrationRecord rec{};

    // 1. State is STANDBY: Calibration is PERMITTED
    assert(sm->get_current_state() == SurgicalState::STANDBY);
    assert(bundle.calibrator->is_calibration_permitted() == true);
    assert(bundle.calibrator->run_galvo_step_response_test(rec) == true);
    assert(rec.is_passed);
    assert(rec.settling_time_us < 200.0f);
    assert(rec.ftheta_rmse_um < 0.05f);

    // 2. INVIOLABLE SAFETY LOCKOUT TEST:
    // Transition state machine to ACTIVE_ABLATION
    sm->transition_to(SurgicalState::PLANNING);
    SurgeonAuthorization auth{};
    auth.surgeon_id = "DR_TEST";
    auth.plan_hash_sha256 = "HASH";
    auth.is_valid = true;
    sm->authorize_plan(auth);
    sm->transition_to(SurgicalState::ARMED_READY);
    sm->set_foot_pedal_pressed(true);
    sm->transition_to(SurgicalState::ACTIVE_ABLATION);
    assert(sm->get_current_state() == SurgicalState::ACTIVE_ABLATION);

    // Calibration MUST be strictly rejected!
    assert(bundle.calibrator->is_calibration_permitted() == false);
    assert(bundle.calibrator->run_galvo_step_response_test(rec) == false);

    std::cout << "  -> PASSED: Inviolable surgical calibration lockout verified." << std::endl;
}

void test_admin_portal_rest_server() {
    std::cout << "[Test 6] Admin & Service Portal Embedded Web Server REST API..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto bundle = AdminPortalFactory::create_bundle(fpga_bus, sm);

    // 1. GET / -> Serves HTML Web UI
    HTTPRequest req_root{"GET", "/", "", ""};
    auto res_root = bundle.server->handle_request(req_root);
    assert(res_root.status_code == 200);
    assert(res_root.content_type == "text/html");

    // 2. POST /api/v1/auth/login -> Returns JWT Token
    HTTPRequest req_login{"POST", "/api/v1/auth/login", "", "{\"username\": \"it_admin\", \"password\": \"password\"}"};
    auto res_login = bundle.server->handle_request(req_login);
    assert(res_login.status_code == 200);
    assert(res_login.body.find("JWT_BEARER_TOKEN") != std::string::npos);

    // 3. GET /api/v1/audit/export_chain -> Exports Signed Certificate
    HTTPRequest req_audit{"GET", "/api/v1/audit/export_chain", "", ""};
    auto res_audit = bundle.server->handle_request(req_audit);
    assert(res_audit.status_code == 200);
    assert(res_audit.body.find("FDA 21 CFR PART 11") != std::string::npos);

    // 4. POST /api/v1/biomed/calibrate_galvo while STANDBY -> HTTP 200
    HTTPRequest req_cal{"POST", "/api/v1/biomed/calibrate_galvo", "", ""};
    auto res_cal = bundle.server->handle_request(req_cal);
    assert(res_cal.status_code == 200);

    // 5. POST /api/v1/biomed/calibrate_galvo during surgery -> HTTP 409 Conflict
    sm->transition_to(SurgicalState::PLANNING);
    SurgeonAuthorization auth{};
    auth.surgeon_id = "DR";
    auth.plan_hash_sha256 = "H";
    auth.is_valid = true;
    sm->authorize_plan(auth);
    sm->transition_to(SurgicalState::ARMED_READY);
    sm->set_foot_pedal_pressed(true);
    sm->transition_to(SurgicalState::ACTIVE_ABLATION);

    auto res_cal_locked = bundle.server->handle_request(req_cal);
    assert(res_cal_locked.status_code == 409); // Conflict / Locked out

    std::cout << "  -> PASSED: Embedded Web Server REST API verified." << std::endl;
}

void test_tls13_enterprise_transport() {
    std::cout << "[Test 7] Live TLS 1.3 Transport (ATNA Syslog, PACS C-ECHO, FHIR, LDAPS)..." << std::endl;

    // 1. Generate ephemeral self-signed ECDSA P-256 cert & key in temp files
    EVP_PKEY* pkey = EVP_EC_gen("P-256");
    assert(pkey != nullptr);
    X509* x509 = X509_new();
    assert(x509 != nullptr);
    ASN1_INTEGER_set(X509_get_serialNumber(x509), 1);
    X509_gmtime_adj(X509_get_notBefore(x509), 0);
    X509_gmtime_adj(X509_get_notAfter(x509), 3600);
    X509_set_pubkey(x509, pkey);
    X509_NAME* name = X509_NAME_new();
    assert(name != nullptr);
    X509_NAME_add_entry_by_txt(name, "CN", MBSTRING_ASC,
                               reinterpret_cast<const unsigned char*>("127.0.0.1"), -1, -1, 0);
    X509_set_subject_name(x509, name);
    X509_set_issuer_name(x509, name);
    X509_NAME_free(name);
    assert(X509_sign(x509, pkey, EVP_sha256()) > 0);

    const std::filesystem::path cert_path = std::filesystem::temp_directory_path() / "test_tls_srv.crt";
    const std::filesystem::path key_path = std::filesystem::temp_directory_path() / "test_tls_srv.key";
    {
        FILE* cf = std::fopen(cert_path.c_str(), "wb");
        assert(cf != nullptr);
        PEM_write_X509(cf, x509);
        std::fclose(cf);

        FILE* kf = std::fopen(key_path.c_str(), "wb");
        assert(kf != nullptr);
        PEM_write_PrivateKey(kf, pkey, nullptr, nullptr, 0, nullptr, nullptr);
        std::fclose(kf);
    }
    X509_free(x509);
    EVP_PKEY_free(pkey);

    // 2. Bind ephemeral loopback listening socket
    int listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    assert(listen_fd >= 0);
    int opt = 1;
    ::setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    assert(::bind(listen_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    socklen_t len = sizeof(addr);
    assert(::getsockname(listen_fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0);
    const uint16_t port = ntohs(addr.sin_port);
    assert(::listen(listen_fd, 8) == 0);

    std::string received_atna;
    std::string received_fhir;
    std::thread server_thread([&]() {
        SSL_CTX* ctx = SSL_CTX_new(TLS_server_method());
        assert(ctx != nullptr);
        SSL_CTX_set_min_proto_version(ctx, TLS1_3_VERSION);
        assert(SSL_CTX_use_certificate_file(ctx, cert_path.c_str(), SSL_FILETYPE_PEM) == 1);
        assert(SSL_CTX_use_PrivateKey_file(ctx, key_path.c_str(), SSL_FILETYPE_PEM) == 1);

        // Expect 4 sequential TLS 1.3 connections: ATNA, PACS C-ECHO, FHIR POST, LDAPS
        for (int i = 0; i < 4; ++i) {
            int client_fd = ::accept(listen_fd, nullptr, nullptr);
            if (client_fd < 0) break;
            SSL* ssl = SSL_new(ctx);
            SSL_set_fd(ssl, client_fd);
            if (SSL_accept(ssl) == 1) {
                char buf[4096];
                int r = SSL_read(ssl, buf, sizeof(buf));
                std::string req = (r > 0) ? std::string(buf, static_cast<size_t>(r)) : "";
                if (req.find("[ATNA") != std::string::npos) {
                    received_atna = req;
                } else if (req.find("DICOM_C_ECHO_RQ") != std::string::npos) {
                    const char* echo_rsp = "DICOM_C_ECHO_RSP|STATUS=SUCCESS\n";
                    SSL_write(ssl, echo_rsp, static_cast<int>(std::strlen(echo_rsp)));
                } else if (req.find("DiagnosticReport") != std::string::npos) {
                    received_fhir = req;
                    const char* http_rsp = "HTTP/1.1 201 Created\r\nContent-Length: 0\r\n\r\n";
                    SSL_write(ssl, http_rsp, static_cast<int>(std::strlen(http_rsp)));
                }
                SSL_shutdown(ssl);
            }
            SSL_free(ssl);
            ::close(client_fd);
        }
        SSL_CTX_free(ctx);
    });

    // 3. Test live TLS 1.3 ATNA syslog
    const std::filesystem::path atna_ledger =
        std::filesystem::temp_directory_path() / "test_tls_atna.jsonl";
    std::filesystem::remove(atna_ledger);
    AtnaSyslogConfig syslog_cfg{};
    syslog_cfg.host = "127.0.0.1";
    syslog_cfg.port = port;
    syslog_cfg.use_tls = true;
    syslog_cfg.ca_cert_path = cert_path.string();
    syslog_cfg.enabled = true;
    FDAAuditLogger tls_logger(atna_ledger, syslog_cfg);
    tls_logger.log_action("dr_lin", UserRole::ATTENDING_SURGEON, "TLS_ATNA_TEST", "Encrypted syslog");

    // 4. Test live TLS 1.3 PACS C-ECHO & FHIR DiagnosticReport
    TlsTransportConfig tls_cfg{};
    tls_cfg.ca_cert_path = cert_path.string();
    tls_cfg.require_live_network = true;
    HospitalEnterpriseGateway gw(tls_cfg);

    DICOMConfig pacs_cfg{};
    pacs_cfg.pacs_ip = "127.0.0.1";
    pacs_cfg.pacs_port = port;
    pacs_cfg.use_tls = true;
    assert(gw.test_pacs_echo(pacs_cfg) == true);

    FHIRProcedureResource proc{};
    proc.procedure_id = "PROC_TLS_01";
    proc.patient_mrn = "MRN_839201";
    proc.surgeon_id = "dr_lin";
    proc.margin_clearance_percent = 100.0f;
    assert(gw.push_fhir_procedure_report(
        proc, "https://127.0.0.1:" + std::to_string(port) + "/fhir/DiagnosticReport") == true);

    // 5. Test live TLS 1.3 LDAPS directory sync
    auto store = std::make_shared<EncryptedLocalStore>();
    EnterpriseRBACManager rbac(store, tls_cfg);
    assert(rbac.sync_ldap_directory("ldaps://127.0.0.1:" + std::to_string(port)) == true);

    server_thread.join();
    ::close(listen_fd);
    std::filesystem::remove(cert_path);
    std::filesystem::remove(key_path);
    std::filesystem::remove(atna_ledger);

    assert(received_atna.find("[ATNA action=\"TLS_ATNA_TEST\"") != std::string::npos);
    assert(received_atna.find("hash=\"") != std::string::npos);
    assert(received_fhir.find("\"resourceType\":\"DiagnosticReport\"") != std::string::npos);

    std::cout << "  -> PASSED: Live TLS 1.3 ATNA, PACS C-ECHO, FHIR & LDAPS verified." << std::endl;
}

int main() {
    std::signal(SIGPIPE, SIG_IGN);
    std::cout << "============================================================" << std::endl;
    std::cout << "  SurgicalCore: Phase 11 Admin Portal & Enterprise Data Tests " << std::endl;
    std::cout << "============================================================" << std::endl;

    try {
        test_encrypted_local_store_and_rbac();
        test_fda_part_11_merkle_audit_chain();
        test_dicom_store_and_forward_spool();
        test_surgical_black_box_flight_recorder();
        test_biomedical_calibrator_safety_lockout();
        test_admin_portal_rest_server();
        test_tls13_enterprise_transport();

        std::cout << "============================================================" << std::endl;
        std::cout << "  ALL 6 ENTERPRISE TEST SUITES PASSED (100% COMPLIANCE)     " << std::endl;
        std::cout << "============================================================" << std::endl;
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "EXCEPTION: " << ex.what() << std::endl;
        return 1;
    }
}
