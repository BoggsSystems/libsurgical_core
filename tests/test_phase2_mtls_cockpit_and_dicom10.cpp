#include "appliance_mtls_daemon.hpp"
#include "blackbox_524b_recorder.hpp"
#include "onnx_container_guard.hpp"
#include "procedure_profile_runner.hpp"
#include "surgical_clinical.hpp"
#include "vulkan_renderer.hpp"

#if defined(SURGICAL_COCKPIT_HAS_QT6)
#include <QGuiApplication>
#include "mpr_slice_image_provider.hpp"
#endif

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#define P2_ASSERT(cond)                                                                      \
    do {                                                                                     \
        if (!(cond)) {                                                                       \
            std::cerr << "[PHASE2 FAIL] " #cond " at " << __FILE__ << ":" << __LINE__ << "\n"; \
            std::exit(1);                                                                    \
        }                                                                                    \
    } while (false)

namespace {

std::string extract_json_string_field(const std::string& json, const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    const size_t kpos = json.find(needle);
    if (kpos == std::string::npos) return {};
    const size_t colon = json.find(':', kpos + needle.size());
    if (colon == std::string::npos) return {};
    const size_t q1 = json.find('"', colon + 1U);
    if (q1 == std::string::npos) return {};
    std::string out;
    for (size_t i = q1 + 1U; i < json.size(); ++i) {
        const char c = json[i];
        if (c == '\\' && i + 1U < json.size()) {
            const char esc = json[++i];
            switch (esc) {
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                default: out.push_back(esc); break;
            }
        } else if (c == '"') {
            return out;
        } else {
            out.push_back(c);
        }
    }
    return {};
}

std::string json_escape_str(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 16U);
    for (const char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default: out.push_back(c); break;
        }
    }
    return out;
}

void test_mtls_daemon_handshake_deploy_closed_loop_and_524b() {
    std::cout << "[Phase 2 Test 1] OpenSSL TLS 1.3 Mutual-TLS (:8443) Daemon, Rogue-CA Rejection & 524B Cert...\n";
    using namespace SurgicalCore::ApplianceDaemon;

    const MtlsTestPkiBundle pki = AppliancePkiGenerator::generate_test_mtls_bundle();
    P2_ASSERT(!pki.root_ca_cert_pem.empty());
    P2_ASSERT(!pki.server_cert_pem.empty());
    P2_ASSERT(!pki.workstation_client_cert_pem.empty());
    P2_ASSERT(!pki.rogue_client_cert_pem.empty());

    const std::string expected_client_cn =
        AppliancePkiGenerator::extract_x509_common_name(pki.workstation_client_cert_pem);
    const std::string expected_client_fp =
        AppliancePkiGenerator::compute_x509_sha256_fingerprint_hex(pki.workstation_client_cert_pem);
    P2_ASSERT(expected_client_cn == "biomed-workstation-01");
    P2_ASSERT(expected_client_fp.size() == 64U);

    ApplianceDaemonConfig dcfg{};
    dcfg.bind_address = "127.0.0.1";
    dcfg.port = 0; // Ephemeral port for deterministic parallel test isolation
    dcfg.root_ca_cert_pem = pki.root_ca_cert_pem;
    dcfg.server_cert_pem = pki.server_cert_pem;
    dcfg.server_privkey_pem = pki.server_privkey_pem;

    ApplianceMtlsDaemon daemon(dcfg);
    std::string start_err;
    P2_ASSERT(daemon.start(start_err));
    const uint16_t port = daemon.bound_port();
    P2_ASSERT(port > 0U);
    std::cout << "  -> Bound ephemeral TLS 1.3 mTLS listener on 127.0.0.1:" << port << "\n";

    // 1. Rogue-CA client MUST be rejected by OpenSSL SSL_VERIFY_PEER | SSL_VERIFY_FAIL_IF_NO_PEER_CERT
    {
        ApplianceMtlsClientConfig rogue_cfg{};
        rogue_cfg.host = "127.0.0.1";
        rogue_cfg.port = port;
        rogue_cfg.root_ca_cert_pem = pki.root_ca_cert_pem;
        rogue_cfg.client_cert_pem = pki.rogue_client_cert_pem;
        rogue_cfg.client_privkey_pem = pki.rogue_client_privkey_pem;

        ApplianceMtlsClient rogue_client(rogue_cfg);
        const auto rogue_resp = rogue_client.get_health();
        P2_ASSERT(!rogue_resp.transport_ok);
    }

    // 2. Client presenting NO client X.509 certificate MUST also be rejected
    {
        ApplianceMtlsClientConfig nocert_cfg{};
        nocert_cfg.host = "127.0.0.1";
        nocert_cfg.port = port;
        nocert_cfg.root_ca_cert_pem = pki.root_ca_cert_pem;

        ApplianceMtlsClient nocert_client(nocert_cfg);
        const auto nocert_resp = nocert_client.get_health();
        P2_ASSERT(!nocert_resp.transport_ok);
    }
    P2_ASSERT(daemon.rejected_tls_handshakes() >= 2ULL);

    // 3. Authorized Root-CA Workstation Client connects over TLS 1.3 mTLS
    ApplianceMtlsClientConfig ok_cfg{};
    ok_cfg.host = "127.0.0.1";
    ok_cfg.port = port;
    ok_cfg.root_ca_cert_pem = pki.root_ca_cert_pem;
    ok_cfg.client_cert_pem = pki.workstation_client_cert_pem;
    ok_cfg.client_privkey_pem = pki.workstation_client_privkey_pem;

    ApplianceMtlsClient client(ok_cfg);
    const auto health0 = client.get_health();
    P2_ASSERT(health0.transport_ok && health0.status_code == 200);
    P2_ASSERT(health0.tls_version == "TLSv1.3");
    P2_ASSERT(extract_json_string_field(health0.body, "client_cn") == "biomed-workstation-01");
    P2_ASSERT(extract_json_string_field(health0.body, "client_cert_sha256") == expected_client_fp);
    P2_ASSERT(health0.body.find("\"armed\":false") != std::string::npos);

    // 4. Negative deploy test A: Rogue signer_cert_pem inside deploy payload -> 403 Forbidden
    const std::string oct_json =
        SurgicalCore::Benchmark::ProcedureProfileRunner::embedded_canonical_profile_json(
            "oct_laser_microablation");
    P2_ASSERT(!oct_json.empty());
    {
        const std::string bad_signer_body =
            "{\"profile_id\":\"oct_laser_microablation\","
            "\"signer_cert_pem\":\"" + json_escape_str(pki.rogue_client_cert_pem) + "\","
            "\"payload_json\":\"" + json_escape_str(oct_json) + "\"}";
        const auto bad_resp = client.deploy_profile(bad_signer_body);
        P2_ASSERT(bad_resp.transport_ok && bad_resp.status_code == 403);
    }

    // 5. Negative deploy test B: Bright-Line PHYSICAL_SILICON lockout on synthetic ONNX -> 403 Forbidden
    {
        const std::string silicon_body =
            "{\"profile_id\":\"oct_laser_microablation\","
            "\"execution_target_mode\":\"PHYSICAL_SILICON\","
            "\"payload_json\":\"" + json_escape_str(oct_json) + "\"}";
        const auto veto_resp = client.deploy_profile(silicon_body);
        P2_ASSERT(veto_resp.transport_ok && veto_resp.status_code == 403);
        P2_ASSERT(veto_resp.body.find("BRIGHT_LINE_VETO") != std::string::npos);
    }

    // 6. Valid Root-CA signed WorkstationProfilePacket v2.0 deploy -> 200 OK
    {
        const std::string onnx_sha =
            "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e";
        const std::string signoff_id = "RUO-BENCHMARK-OCT-01";
        const std::string manifest_sig =
            SurgicalCore::AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
                onnx_sha, signoff_id, pki.workstation_client_privkey_pem);
        P2_ASSERT(!manifest_sig.empty());

        const std::string payload_sha =
            SurgicalCore::AI::OnnxContainerGuard::compute_buffer_sha256_hex(
                reinterpret_cast<const uint8_t*>(oct_json.data()), oct_json.size());

        const std::string signed_deploy_body =
            "{\"cart_id\":\"CART-01\","
            "\"profile_id\":\"oct_laser_microablation\","
            "\"execution_target_mode\":\"VIRTUAL_HIL\","
            "\"payload_sha256_hex\":\"" + payload_sha + "\","
            "\"ai_manifest_ecdsa_sig_hex\":\"" + manifest_sig + "\","
            "\"signer_cert_pem\":\"" + json_escape_str(pki.workstation_client_cert_pem) + "\","
            "\"payload_json\":\"" + json_escape_str(oct_json) + "\"}";

        const auto deploy_resp = client.deploy_profile(signed_deploy_body);
        P2_ASSERT(deploy_resp.transport_ok && deploy_resp.status_code == 200);
        P2_ASSERT(deploy_resp.body.find("\"deployed\":true") != std::string::npos);
        P2_ASSERT(extract_json_string_field(deploy_resp.body, "profile_id") == "oct_laser_microablation");
    }

    // 7. Arm -> Step 6 closed-loop ticks -> Check health -> Disarm -> Export & verify 524B certificate
    const auto arm_resp = client.arm();
    P2_ASSERT(arm_resp.transport_ok && arm_resp.status_code == 200);
    P2_ASSERT(arm_resp.body.find("\"armed\":true") != std::string::npos);

    const auto step_resp = client.step(6);
    P2_ASSERT(step_resp.transport_ok && step_resp.status_code == 200);
    P2_ASSERT(step_resp.body.find("\"ticks_completed\":6") != std::string::npos);
    P2_ASSERT(step_resp.body.find("\"saf01_latched\":false") != std::string::npos);

    const auto health1 = client.get_health();
    P2_ASSERT(health1.transport_ok && health1.status_code == 200);
    P2_ASSERT(health1.body.find("\"armed\":true") != std::string::npos);
    P2_ASSERT(health1.body.find("\"ticks_executed\":6") != std::string::npos);

    const auto disarm_resp = client.disarm();
    P2_ASSERT(disarm_resp.transport_ok && disarm_resp.status_code == 200);
    P2_ASSERT(disarm_resp.body.find("\"armed\":false") != std::string::npos);

    const auto cert_resp = client.get_blackbox_certificate();
    P2_ASSERT(cert_resp.transport_ok && cert_resp.status_code == 200);
    P2_ASSERT(cert_resp.body.find("\"zero_phi\":true") != std::string::npos);
    P2_ASSERT(cert_resp.body.find("\"ledger_integrity_verified\":true") != std::string::npos);

    const std::string tip_hash = extract_json_string_field(cert_resp.body, "tip_chain_hash_sha256");
    const std::string body_sha = extract_json_string_field(cert_resp.body, "certificate_body_sha256");
    const std::string body_sig = extract_json_string_field(cert_resp.body, "certificate_ecdsa_p256_sig_hex");
    const std::string dev_pub = extract_json_string_field(cert_resp.body, "device_pubkey_pem");
    P2_ASSERT(tip_hash.size() == 64U);
    P2_ASSERT(body_sha.size() == 64U);
    P2_ASSERT(!body_sig.empty());
    P2_ASSERT(SurgicalCore::Safety::BlackBox524BRecorder::verify_ecdsa_p256_hex(
        body_sha, body_sig, dev_pub));

    const auto audit = daemon.audit_log();
    P2_ASSERT(audit.size() >= 7U);
    P2_ASSERT(audit.front().client_cn == "biomed-workstation-01");
    P2_ASSERT(audit.front().client_cert_sha256 == expected_client_fp);

    daemon.stop();
    P2_ASSERT(!daemon.is_running());
    std::cout << "  -> PASSED: TLS 1.3 mTLS handshake, rogue-CA rejection, closed-loop stepping & 524B cert verified.\n";
}

void test_honest_vulkan_capability_and_fast_dicom_part10_roundtrip(std::string& out_dcm_path) {
    std::cout << "[Phase 2 Test 2] Honest Vulkan Capability & <20 ms Staging + DICOM Part 10 3D Round-Trip...\n";

    // 1. Honest VulkanRenderer capability reporting
    SurgicalCore::Renderer::VulkanRenderer vk_renderer;
    const auto dev_info = vk_renderer.get_device_info();
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    P2_ASSERT(vk_renderer.is_native_vulkan_linked());
    P2_ASSERT(dev_info.is_native_vulkan_linked);
    P2_ASSERT(dev_info.is_hardware_gpu);
    P2_ASSERT(dev_info.backend_mode ==
                  SurgicalCore::Renderer::Vulkan::ComputeBackendMode::MOLTENVK_PORTABILITY ||
              dev_info.backend_mode ==
                  SurgicalCore::Renderer::Vulkan::ComputeBackendMode::NATIVE_VULKAN_1_3);
#else
    P2_ASSERT(!vk_renderer.is_native_vulkan_linked());
    P2_ASSERT(!dev_info.is_native_vulkan_linked);
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    P2_ASSERT(dev_info.is_hardware_gpu);
    P2_ASSERT(dev_info.backend_mode ==
              SurgicalCore::Renderer::Vulkan::ComputeBackendMode::APPLE_METAL_HARDWARE_GPU);
#else
    P2_ASSERT(dev_info.backend_mode ==
              SurgicalCore::Renderer::Vulkan::ComputeBackendMode::HEADLESS_SIMD_FALLBACK);
#endif
#endif

    // 2. Fast <100 ms (target <20 ms) 16.7 MB outbox staging
    using namespace SurgicalCore::Clinical;
    const std::string spool_base = "phase2_fast_spool_test.db";
    std::filesystem::remove_all(spool_base + "_spool");
    {
        ClinicalRepository repo(spool_base);
        const size_t vol_16mb_len = 256ULL * 256ULL * 128ULL * 2ULL;
        std::vector<uint8_t> large_vol(vol_16mb_len, 0x5AU);

        StageExportRequest req{};
        req.patient_id = "MRN_PHASE2_FAST";
        req.surgeon_id = "DR_PHASE2";
        req.stage_index = 1;
        req.dim_x = 256;
        req.dim_y = 256;
        req.dim_z = 256;

        std::string job_id;
        const auto t0 = std::chrono::steady_clock::now();
        const bool ok = repo.export_stage(req, large_vol.data(), large_vol.size(), job_id);
        const auto t1 = std::chrono::steady_clock::now();
        const double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        std::cout << "  -> 16.7 MB Outbox Stage Latency: " << elapsed_ms << " ms\n";
        P2_ASSERT(ok);
        P2_ASSERT(elapsed_ms < 20.0);
    }
    std::filesystem::remove_all(spool_base + "_spool");

    // 3. Full 64x64x64 3D DICOM Part 10 write + read round-trip with structured lesion & safety floor
    const uint32_t dim = 64U;
    std::vector<uint8_t> synth_voxels(static_cast<size_t>(dim) * dim * dim, 0U);
    for (uint32_t z = 0; z < dim; ++z) {
        for (uint32_t y = 0; y < dim; ++y) {
            for (uint32_t x = 0; x < dim; ++x) {
                const size_t idx = (static_cast<size_t>(z) * dim + y) * dim + x;
                const float dx = static_cast<float>(x) - 32.0f;
                const float dy = static_cast<float>(y) - 32.0f;
                const float dz = static_cast<float>(z) - 20.0f;
                const float r2 = dx * dx + dy * dy + dz * dz;
                if (z >= 48U) {
                    synth_voxels[idx] = 248U; // Critical d_SDF safety floor (>= 0.93 * 255)
                } else if (r2 <= 100.0f) {
                    synth_voxels[idx] = 210U; // Malignant tumor nodule (~0.82 * 255)
                } else if (z >= 8U) {
                    synth_voxels[idx] = static_cast<uint8_t>(95U + ((x + y + z) % 25U));
                } else {
                    synth_voxels[idx] = 8U;
                }
            }
        }
    }

    StageExportRequest dcm_req{};
    dcm_req.patient_id = "MRN_DICOM10_3D";
    dcm_req.surgeon_id = "DR_COCKPIT";
    dcm_req.stage_index = 1;
    dcm_req.margin_clearance_percent = 99.7f;
    dcm_req.dim_x = dim;
    dcm_req.dim_y = dim;
    dcm_req.dim_z = dim;

    out_dcm_path = "phase2_cockpit_3d_volume.dcm";
    P2_ASSERT(DicomPart10IO::write_file(
        out_dcm_path, dcm_req, synth_voxels.data(), synth_voxels.size(), "OT"));

    DicomPart10VolumeData read_back{};
    P2_ASSERT(DicomPart10IO::read_file(out_dcm_path, read_back));
    P2_ASSERT(read_back.transfer_syntax_uid == "1.2.840.10008.1.2.1");
    P2_ASSERT(read_back.modality == "OT");
    P2_ASSERT(read_back.patient_id == "MRN_DICOM10_3D");
    P2_ASSERT(read_back.photometric_interpretation == "MONOCHROME2");
    P2_ASSERT(read_back.samples_per_pixel == 1U);
    P2_ASSERT(read_back.dim_x == dim && read_back.dim_y == dim && read_back.dim_z == dim);
    P2_ASSERT(read_back.bits_allocated == 8U && read_back.bits_stored == 8U && read_back.high_bit == 7U);
    P2_ASSERT(read_back.voxels == synth_voxels);

    std::cout << "  -> PASSED: Honest Vulkan capability & zero-corruption 64x64x64 DICOM Part 10 round-trip verified.\n";
}

#if defined(SURGICAL_COCKPIT_HAS_QT6)
void test_live_streaming_cockpit_mpr_onnx_and_dicom_import(const std::string& dcm_path) {
    std::cout << "[Phase 2 Test 3] Live Streaming MprSliceImageProvider, ONNX Overlay & DICOM Part 10 Import...\n";
    using namespace SurgicalCore::Cockpit;

    MprSliceImageProvider provider("oct_laser_microablation");
    P2_ASSERT(provider.live_stream_frame_index() == 0ULL);

    QSize sz;
    const QImage axial_t0 = provider.requestImage(QStringLiteral("axial?rev=0"), &sz, QSize(160, 160));
    const QImage sag_t0 = provider.requestImage(QStringLiteral("sagittal?rev=0"), &sz, QSize(160, 160));
    const QImage proj_t0 = provider.requestImage(QStringLiteral("projection?rev=0"), &sz, QSize(160, 160));
    P2_ASSERT(!axial_t0.isNull() && !sag_t0.isNull() && !proj_t0.isNull());

    // Advance live streaming frames and assert dynamic slice updates across ticks
    P2_ASSERT(provider.advance_live_stream_frame());
    P2_ASSERT(provider.advance_live_stream_frame());
    P2_ASSERT(provider.live_stream_frame_index() == 2ULL);

    const QImage axial_t2 = provider.requestImage(QStringLiteral("axial?rev=2"), &sz, QSize(160, 160));
    const QImage sag_t2 = provider.requestImage(QStringLiteral("sagittal?rev=2"), &sz, QSize(160, 160));
    const QImage proj_t2 = provider.requestImage(QStringLiteral("projection?rev=2"), &sz, QSize(160, 160));

    P2_ASSERT(std::memcmp(axial_t0.constBits(), axial_t2.constBits(), static_cast<size_t>(axial_t0.sizeInBytes())) != 0);
    P2_ASSERT(std::memcmp(sag_t0.constBits(), sag_t2.constBits(), static_cast<size_t>(sag_t0.sizeInBytes())) != 0);
    P2_ASSERT(std::memcmp(proj_t0.constBits(), proj_t2.constBits(), static_cast<size_t>(proj_t0.sizeInBytes())) != 0);

    // Enable real ONNXInferenceEngine 3D tumor probability & SDF iso-contour overlay
    P2_ASSERT(provider.set_onnx_inference_overlay_enabled(true));
    P2_ASSERT(provider.is_onnx_inference_overlay_enabled());
    P2_ASSERT(provider.last_onnx_min_sdf_um() > 0.0f);

    const QImage onnx_coronal = provider.requestImage(QStringLiteral("coronal?rev=3"), &sz, QSize(160, 160));
    P2_ASSERT(!onnx_coronal.isNull());

    // Import DICOM Part 10 3D volume directly into MprSliceImageProvider
    P2_ASSERT(provider.load_dicom_part10_volume(dcm_path));
    P2_ASSERT(provider.loaded_dicom_patient_id() == "MRN_DICOM10_3D");

    const QImage dcm_axial = provider.requestImage(QStringLiteral("axial?rev=4"), &sz, QSize(160, 160));
    const QImage dcm_coronal = provider.requestImage(QStringLiteral("coronal?rev=4"), &sz, QSize(160, 160));
    P2_ASSERT(!dcm_axial.isNull() && !dcm_coronal.isNull());

    std::cout << "  -> PASSED: Live streaming MPR ticks, real 3D ONNX SDF overlay ("
              << provider.last_onnx_min_sdf_um() << " um), and DICOM Part 10 import verified.\n";
}
#endif

} // namespace

int main(int argc, char* argv[]) {
#if defined(SURGICAL_COCKPIT_HAS_QT6)
    qputenv("QT_QPA_PLATFORM", QByteArrayLiteral("offscreen"));
    QGuiApplication app(argc, argv);
#else
    (void)argc;
    (void)argv;
#endif

    std::cout << "====================================================================\n"
              << " SurgicalCore Phase 2 Verification Suite (mTLS, Live MPR & DICOM 10)\n"
              << "====================================================================\n";

    test_mtls_daemon_handshake_deploy_closed_loop_and_524b();

    std::string dcm_path;
    test_honest_vulkan_capability_and_fast_dicom_part10_roundtrip(dcm_path);

#if defined(SURGICAL_COCKPIT_HAS_QT6)
    test_live_streaming_cockpit_mpr_onnx_and_dicom_import(dcm_path);
#endif

    if (!dcm_path.empty()) {
        std::filesystem::remove(dcm_path);
    }

    std::cout << "====================================================================\n"
              << " ALL PHASE 2 VERIFICATION TESTS PASSED 100%\n"
              << "====================================================================\n";
    return 0;
}
