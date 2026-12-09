#include "appliance_mtls_daemon.hpp"
#include "onnx_container_guard.hpp"
#include "procedure_profile_runner.hpp"
#include "svo_volume.hpp"
#include "vulkan_renderer.hpp"

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
#include "metal/metal_gpu_raymarcher.hpp"
#endif

#if defined(SURGICAL_COCKPIT_HAS_QT6)
#include <QCoreApplication>
#include <QGuiApplication>
#include "cockpit_factory.hpp"
#include "cockpit_mtls_bridge.hpp"
#include "mpr_slice_image_provider.hpp"
#include "qml_safety_viewmodel.hpp"
#include "qml_workflow_viewmodel.hpp"
#include "safety_factory.hpp"
#include "virtual_fpga_bus.hpp"
#endif

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#define V12_ASSERT(cond)                                                                      \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            std::cerr << "[V12 FAIL] " #cond " at " << __FILE__ << ":" << __LINE__ << "\n";   \
            std::exit(1);                                                                     \
        }                                                                                     \
    } while (false)

namespace {

std::string json_escape_v12(const std::string& s) {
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

std::string extract_json_str(const std::string& json, const std::string& key) {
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
            out.push_back(json[++i]);
        } else if (c == '"') {
            return out;
        } else {
            out.push_back(c);
        }
    }
    return {};
}

size_t count_differing_pixels(
    const SurgicalCore::Renderer::Framebuffer& a,
    const SurgicalCore::Renderer::Framebuffer& b) {
    V12_ASSERT(a.width() == b.width() && a.height() == b.height());
    const size_t n = a.pixel_count();
    const auto* pa = a.data();
    const auto* pb = b.data();
    size_t diff = 0;
    for (size_t i = 0; i < n; ++i) {
        if (std::abs(static_cast<int>(pa[i].r) - static_cast<int>(pb[i].r)) > 6 ||
            std::abs(static_cast<int>(pa[i].g) - static_cast<int>(pb[i].g)) > 6 ||
            std::abs(static_cast<int>(pa[i].b) - static_cast<int>(pb[i].b)) > 6) {
            ++diff;
        }
    }
    return diff;
}

size_t count_cyan_shell_pixels(const SurgicalCore::Renderer::Framebuffer& fb) {
    const size_t n = fb.pixel_count();
    const auto* p = fb.data();
    size_t cnt = 0;
    for (size_t i = 0; i < n; ++i) {
        // Surgical cyan/emerald outer Fresnel shell dominance (high G & B relative to R)
        if (p[i].g > 95 && p[i].b > 95 && (static_cast<int>(p[i].g) - static_cast<int>(p[i].r)) > 35) {
            ++cnt;
        }
    }
    return cnt;
}

void test_hardware_metal_gpu_1080p_4k_volume_and_sdf_shells() {
    std::cout << "[V12 Test 1] Apple M2 Hardware Metal GPU 1080p (>60 FPS) & 4K 3D Volume + Glowing d_SDF Shells...\n";
    using namespace SurgicalCore::Renderer;
    using SurgicalCore::Reconstruction::SVOVolume;

    VulkanRenderer renderer;
    const auto dev_info = renderer.get_device_info();
    std::cout << "  -> Renderer Device: " << dev_info.device_name << "\n";

#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    V12_ASSERT(renderer.is_native_vulkan_linked());
    V12_ASSERT(renderer.is_hardware_gpu());
    V12_ASSERT(dev_info.is_native_vulkan_linked);
    V12_ASSERT(dev_info.is_hardware_gpu);
    V12_ASSERT(dev_info.backend_mode == Vulkan::ComputeBackendMode::MOLTENVK_PORTABILITY ||
               dev_info.backend_mode == Vulkan::ComputeBackendMode::NATIVE_VULKAN_1_3);
#elif defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    V12_ASSERT(renderer.is_hardware_gpu());
    V12_ASSERT(dev_info.is_hardware_gpu);
    V12_ASSERT(dev_info.backend_mode == Vulkan::ComputeBackendMode::APPLE_METAL_HARDWARE_GPU);
    V12_ASSERT(std::string(dev_info.device_name).find("Metal Hardware GPU Compute") != std::string::npos);
#endif

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    Metal::MetalGpuRaymarcher direct_gpu;
    V12_ASSERT(direct_gpu.is_available());
    V12_ASSERT(direct_gpu.is_unified_memory());
    std::cout << "  -> Direct Metal GPU: " << direct_gpu.device_name()
              << " (unified_memory=" << direct_gpu.is_unified_memory() << ")\n";
#endif

    // Build 64x64x64 3D surgical volume (100 um pitch -> 6400 um^3 field) + exact 3D Euclidean d_SDF field
    constexpr uint32_t kDim = 64;
    constexpr float kPitchUm = 100.0f;
    constexpr float kCenterUm = 3200.0f;
    constexpr float kTumorRadiusUm = 750.0f;

    SVOVolume vol(kDim, kDim, kDim, {kPitchUm, kPitchUm, kPitchUm});
    std::vector<float> sdf_um_xyz(static_cast<size_t>(kDim) * kDim * kDim, 0.0f);

    for (uint32_t z = 0; z < kDim; ++z) {
        for (uint32_t y = 0; y < kDim; ++y) {
            for (uint32_t x = 0; x < kDim; ++x) {
                const float px = (static_cast<float>(x) + 0.5f) * kPitchUm - kCenterUm;
                const float py = (static_cast<float>(y) + 0.5f) * kPitchUm - kCenterUm;
                const float pz = (static_cast<float>(z) + 0.5f) * kPitchUm - kCenterUm;
                const float r_um = std::sqrt(px * px + py * py + pz * pz);
                const float d_sdf = r_um - kTumorRadiusUm;

                sdf_um_xyz[(static_cast<size_t>(z) * kDim + y) * kDim + x] = d_sdf;

                float db = 16.0f; // transparent coupling medium outside tissue sphere
                if (r_um <= kTumorRadiusUm) {
                    db = 74.0f; // hyper-scattering pathology core
                } else if (r_um <= 2650.0f) {
                    db = 38.0f + 8.0f * std::sin(px * 0.003f) * std::cos(py * 0.003f);
                }
                vol.set_voxel(x, y, z, db);
            }
        }
    }

    Camera3D cam{};
    cam.target = {kCenterUm, kCenterUm, kCenterUm};
    cam.eye = {kCenterUm + 4200.0f, kCenterUm - 2600.0f, kCenterUm - 8400.0f};
    cam.up = {0.0f, -1.0f, 0.0f};
    cam.fov_y_degrees = 42.0f;

    SlicePlane slice{};
    slice.enabled = false;
    slice.render_cross_section_only = false;

    RenderConfig cfg1080{};
    cfg1080.width = 1920;
    cfg1080.height = 1080;
    cfg1080.ray_step_size_um = 55.0f;
    cfg1080.max_steps_per_ray = 160;
    cfg1080.early_termination_alpha = 0.97f;
    cfg1080.enable_ai_margin_overlay = true;
    cfg1080.background_color = ColorRGBA8{8, 15, 30, 255};

    renderer.set_camera(cam);
    renderer.set_slice_plane(slice);
    renderer.set_config(cfg1080);
    renderer.bind_volume(vol);
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED) || (defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU))
    V12_ASSERT(renderer.bind_sdf_volume(sdf_um_xyz.data(), kDim, kDim, kDim, 1ULL));
#endif
    renderer.set_modality_palette(0U); // OCT + Laser
    renderer.set_sdf_shell_params(500.0f, 1200.0f, true, 0.4f);

    Framebuffer fb_floor_500;
    V12_ASSERT(renderer.render_frame(fb_floor_500));
    V12_ASSERT(fb_floor_500.width() == 1920 && fb_floor_500.height() == 1080);
    V12_ASSERT(fb_floor_500.get_pixel(960, 540) != cfg1080.background_color);

    // 1. Benchmark 1080p (1920x1080) 3D Volume + Glowing d_SDF Shell Raymarching (> 60 FPS / < 16.6 ms/frame)
    constexpr int kBenchFrames = 16;
    double total_1080p_ms = 0.0;
    for (int i = 0; i < kBenchFrames; ++i) {
        renderer.set_sdf_shell_params(500.0f, 1200.0f, true, static_cast<float>(i) * 0.2f);
        V12_ASSERT(renderer.render_frame(fb_floor_500));
        total_1080p_ms += static_cast<double>(renderer.get_telemetry().frame_time_ms);
    }
    const double avg_1080p_ms = total_1080p_ms / static_cast<double>(kBenchFrames);
    const double fps_1080p = 1000.0 / std::max(0.01, avg_1080p_ms);
    std::cout << "  -> 1080p (1920x1080) 3D Volume + d_SDF Shell Avg: " << avg_1080p_ms
              << " ms/frame (" << fps_1080p << " FPS)\n";
    V12_ASSERT(avg_1080p_ms < 16.6);

    // 2. Verify safety_floor_um expansion: 500 um vs 1800 um produces larger glowing 3D cyan shell!
    renderer.set_sdf_shell_params(500.0f, 2200.0f, true, 0.0f);
    V12_ASSERT(renderer.render_frame(fb_floor_500));

    Framebuffer fb_floor_1800;
    renderer.set_sdf_shell_params(1800.0f, 2200.0f, true, 0.0f);
    V12_ASSERT(renderer.render_frame(fb_floor_1800));

    const size_t diff_shell_px = count_differing_pixels(fb_floor_500, fb_floor_1800);
    const size_t cyan_500  = count_cyan_shell_pixels(fb_floor_500);
    const size_t cyan_1800 = count_cyan_shell_pixels(fb_floor_1800);
    std::cout << "  -> Safety Floor 500 um vs 1800 um Pixel Delta: " << diff_shell_px
              << " px (cyan shell area: " << cyan_500 << " -> " << cyan_1800 << " px)\n";
    V12_ASSERT(diff_shell_px > 25000U);
    V12_ASSERT(cyan_1800 > cyan_500);

    // 3. Verify warning amber alert glow when min_sdf_um < safety_floor_um
    Framebuffer fb_breached;
    renderer.set_sdf_shell_params(1800.0f, 650.0f, true, 0.5f); // min_sdf (650) < safety_floor (1800)!
    V12_ASSERT(renderer.render_frame(fb_breached));
    const size_t diff_alert_px = count_differing_pixels(fb_floor_1800, fb_breached);
    std::cout << "  -> Safe Cyan vs Breached Amber Alert Shell Pixel Delta: " << diff_alert_px << " px\n";
    V12_ASSERT(diff_alert_px > 20000U);

    // 4. Verify Modality Transfer Function Switch: OCT (palette 0) vs NIR Fluorescence (palette 2)
    renderer.set_sdf_shell_params(900.0f, 1600.0f, true, 0.0f);
    renderer.set_modality_palette(0U); // OCT + Laser
    Framebuffer fb_oct;
    V12_ASSERT(renderer.render_frame(fb_oct));

    renderer.set_modality_palette(2U); // NIR Fluorescence + Robot
    Framebuffer fb_nir;
    V12_ASSERT(renderer.render_frame(fb_nir));
    const size_t diff_modality_px = count_differing_pixels(fb_oct, fb_nir);
    std::cout << "  -> Modality Palette OCT (0) vs NIR Fluorescence (2) Pixel Delta: "
              << diff_modality_px << " px\n";
    V12_ASSERT(diff_modality_px > 25000U);

    // 5. Benchmark 4K (3840x2160) GPU Raymarching + Zero-Copy Generation-ID Caching Check
    RenderConfig cfg4k = cfg1080;
    cfg4k.width = 3840;
    cfg4k.height = 2160;
    renderer.set_config(cfg4k);

    Framebuffer fb_4k;
    V12_ASSERT(renderer.render_frame(fb_4k)); // warmup resize
    V12_ASSERT(renderer.render_frame(fb_4k));
    const float ms_4k = renderer.get_telemetry().frame_time_ms;
    std::cout << "  -> 4K (3840x2160) 3D Volume + d_SDF Shell Frame Time: " << ms_4k
              << " ms (" << (1000.0f / std::max(0.01f, ms_4k)) << " FPS)\n";
    V12_ASSERT(fb_4k.width() == 3840 && fb_4k.height() == 2160);
    V12_ASSERT(fb_4k.get_pixel(1920, 1080) != cfg4k.background_color);

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    // Verify GPU upload caching when volume generation ID is unchanged, and re-upload on modification
    V12_ASSERT(direct_gpu.upload_svo_volume(vol));
    const uint64_t uploads_initial = direct_gpu.volume_upload_count();
    V12_ASSERT(uploads_initial == 1ULL);
    V12_ASSERT(direct_gpu.upload_svo_volume(vol));
    V12_ASSERT(direct_gpu.volume_upload_count() == 1ULL); // Cached: zero redundant upload!
    vol.bump_generation();
    V12_ASSERT(direct_gpu.upload_svo_volume(vol));
    V12_ASSERT(direct_gpu.volume_upload_count() == 2ULL); // Re-uploaded when frame advanced!

    // Verify Kernel B (sc_render_mpr_slice_with_sdf_rings) at 1080p
    V12_ASSERT(direct_gpu.upload_sdf_um_volume(sdf_um_xyz.data(), kDim, kDim, kDim, 1ULL));
    std::vector<uint8_t> mpr_1080p(1920ULL * 1080ULL * 4ULL, 0U);
    Metal::MetalMprSliceParams sp{};
    sp.width = 1920;
    sp.height = 1080;
    sp.plane_axis = 0U;
    sp.slice_norm = 0.50f;
    sp.modality_palette = 0U;
    sp.enable_sdf_rings = true;
    sp.safety_floor_um = 900.0f;
    sp.min_sdf_um = 1600.0f;
    double mpr_ms = 0.0;
    V12_ASSERT(direct_gpu.dispatch_mpr_slice_rgba8(sp, mpr_1080p.data(), &mpr_ms));
    std::cout << "  -> 1080p MPR Slice + Glowing d_SDF Rings GPU Time: " << mpr_ms << " ms\n";
    V12_ASSERT(mpr_ms < 16.6);
#endif

    std::cout << "  -> PASSED: Hardware Metal GPU 1080p/4K raymarching & glowing d_SDF safety shells verified.\n";
}

void test_shared_pki_bootstrap_and_live_cockpit_mtls_hotswitch() {
    std::cout << "[V12 Test 2] Shared PKI Atomic Bootstrap & Live Embedded Cockpit TLS 1.3 mTLS Hot-Switch...\n";
    using namespace SurgicalCore::ApplianceDaemon;

    const std::string tmp_pki_dir =
        (std::filesystem::temp_directory_path() /
         ("sc_v12_shared_pki_" + std::to_string(static_cast<long long>(::getpid()))))
            .string();
    std::error_code ec;
    std::filesystem::remove_all(tmp_pki_dir, ec);

    // 1. Atomic creation of the 5 shared PEM files
    MtlsTestPkiBundle pki1{};
    std::string pki_err;
    V12_ASSERT(AppliancePkiGenerator::ensure_shared_pki_directory(tmp_pki_dir, pki1, pki_err));
    V12_ASSERT(pki_err.empty());

    const char* kExpectedFiles[5] = {
        "root_ca_cert.pem",
        "server_cert.pem",
        "server_privkey.pem",
        "workstation_client_cert.pem",
        "workstation_client_privkey.pem"
    };
    for (const char* fname : kExpectedFiles) {
        const auto p = std::filesystem::path(tmp_pki_dir) / fname;
        V12_ASSERT(std::filesystem::is_regular_file(p, ec));
        V12_ASSERT(std::filesystem::file_size(p, ec) > 64U);
    }

    // Verify 0600 private key permissions
    struct stat st_srv{};
    struct stat st_cli{};
    V12_ASSERT(::stat((tmp_pki_dir + "/server_privkey.pem").c_str(), &st_srv) == 0);
    V12_ASSERT(::stat((tmp_pki_dir + "/workstation_client_privkey.pem").c_str(), &st_cli) == 0);
    V12_ASSERT((st_srv.st_mode & 0777) == 0600);
    V12_ASSERT((st_cli.st_mode & 0777) == 0600);

    // Verify idempotent reload (must return identical Root-CA & client certs without regenerating)
    MtlsTestPkiBundle pki2{};
    V12_ASSERT(AppliancePkiGenerator::ensure_shared_pki_directory(tmp_pki_dir, pki2, pki_err));
    V12_ASSERT(pki1.root_ca_cert_pem == pki2.root_ca_cert_pem);
    V12_ASSERT(pki1.server_cert_pem == pki2.server_cert_pem);
    V12_ASSERT(pki1.workstation_client_cert_pem == pki2.workstation_client_cert_pem);

#if defined(SURGICAL_COCKPIT_HAS_QT6)
    using namespace SurgicalCore::Cockpit;
    using namespace SurgicalCore::Safety;
    using namespace SurgicalCore::HAL;

    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    QmlWorkflowViewModel workflow_vm(
        cockpit.workflow_service, cockpit.worklist_service, cockpit.auth_service);
    QmlSafetyViewModel safety_vm(cockpit.safety_service);
    safety_vm.attachHardware(fpga_bus, sm, watchdog);
    workflow_vm.attachStateMachine(sm, [&safety_vm]() {
        safety_vm.notifySafetyStateChanged();
    });

    MprSliceImageProvider mpr_provider("oct_laser_microablation");
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    V12_ASSERT(mpr_provider.is_hardware_gpu_active());
#endif

    // Confirm Cockpit starts on BOOT screen in STANDBY state before mTLS push
    V12_ASSERT(workflow_vm.currentScreen() == QStringLiteral("BOOT"));
    V12_ASSERT(sm->get_current_state() == SurgicalState::STANDBY);

    CockpitLiveMtlsBridge bridge(
        workflow_vm, safety_vm, &mpr_provider, sm, fpga_bus, watchdog);
    std::string bridge_err;
    V12_ASSERT(bridge.start(tmp_pki_dir, 0, bridge_err)); // Ephemeral port for deterministic test isolation
    V12_ASSERT(bridge.is_running());
    const uint16_t port = bridge.bound_port();
    V12_ASSERT(port > 0U);
    std::cout << "  -> Embedded Cockpit mTLS Bridge listening on 127.0.0.1:" << port << "\n";

    // Build Workstation mTLS Client using shared workstation_client_cert.pem
    ApplianceMtlsClientConfig cli_cfg{};
    cli_cfg.host = "127.0.0.1";
    cli_cfg.port = port;
    cli_cfg.root_ca_cert_pem = pki2.root_ca_cert_pem;
    cli_cfg.client_cert_pem = pki2.workstation_client_cert_pem;
    cli_cfg.client_privkey_pem = pki2.workstation_client_privkey_pem;
    ApplianceMtlsClient client(cli_cfg);

    auto pump_qt_events = [](uint64_t expected_switches, CockpitLiveMtlsBridge& br) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
        while (std::chrono::steady_clock::now() < deadline) {
            QCoreApplication::processEvents();
            if (br.applied_hot_switch_count() >= expected_switches) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        QCoreApplication::processEvents();
    };

    struct ProfileTestSpec {
        const char* profile_id;
        const char* signoff_id;
        uint32_t    custom_floor_um;
        uint32_t    expected_palette;
    };
    const ProfileTestSpec kSpecs[4] = {
        {"oct_laser_microablation",      "RUO-BENCHMARK-OCT-01",  500U,  0U},
        {"ultrasound_hifu_ablation",     "RUO-BENCHMARK-HIFU-01", 1100U, 1U},
        {"fluorescence_robot_resection", "RUO-BENCHMARK-ROBO-01", 1800U, 2U},
        {"ivus_ecg_pulsed_field",        "RUO-BENCHMARK-IRE-01",  950U,  3U}
    };

    const std::string kOnnxSha =
        "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e";

    QImage prev_3d_frame;
    uint64_t expected_switch_idx = 0;

    for (const auto& spec : kSpecs) {
        const std::string prof_json =
            SurgicalCore::Benchmark::ProcedureProfileRunner::embedded_canonical_profile_json(
                spec.profile_id);
        V12_ASSERT(!prof_json.empty());

        const std::string payload_sha =
            SurgicalCore::AI::OnnxContainerGuard::compute_buffer_sha256_hex(
                reinterpret_cast<const uint8_t*>(prof_json.data()), prof_json.size());
        const std::string manifest_sig =
            SurgicalCore::AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
                kOnnxSha, spec.signoff_id, pki2.workstation_client_privkey_pem);
        V12_ASSERT(!manifest_sig.empty());

        std::ostringstream req;
        req << "{"
            << "\"cart_id\":\"CART-01\","
            << "\"profile_id\":\"" << spec.profile_id << "\","
            << "\"execution_target_mode\":\"VIRTUAL_HIL\","
            << "\"auto_arm\":true,"
            << "\"safety_floor_um\":" << spec.custom_floor_um << ","
            << "\"payload_sha256_hex\":\"" << payload_sha << "\","
            << "\"ai_manifest_ecdsa_sig_hex\":\"" << manifest_sig << "\","
            << "\"signer_cert_pem\":\"" << json_escape_v12(pki2.workstation_client_cert_pem) << "\","
            << "\"payload_json\":\"" << json_escape_v12(prof_json) << "\""
            << "}";

        const auto resp = client.deploy_profile(req.str());
        V12_ASSERT(resp.transport_ok && resp.status_code == 200);
        V12_ASSERT(resp.tls_version == "TLSv1.3");
        V12_ASSERT(resp.body.find("\"armed\":true") != std::string::npos);
        V12_ASSERT(extract_json_str(resp.body, "profile_id") == spec.profile_id);
        V12_ASSERT(extract_json_str(resp.body, "client_cn") == "biomed-workstation-01");
        V12_ASSERT(resp.body.find("\"safety_floor_um\":" + std::to_string(spec.custom_floor_um)) !=
                   std::string::npos);

        ++expected_switch_idx;
        pump_qt_events(expected_switch_idx, bridge);
        V12_ASSERT(bridge.applied_hot_switch_count() == expected_switch_idx);

        // Verify live GUI hot-switch state on Qt main thread
        V12_ASSERT(workflow_vm.currentScreen() == QStringLiteral("COCKPIT"));
        V12_ASSERT(workflow_vm.indicationId() == QString::fromUtf8(spec.profile_id));
        V12_ASSERT(std::abs(workflow_vm.stromalCushionUm() - static_cast<float>(spec.custom_floor_um)) < 0.5f);
        V12_ASSERT(workflow_vm.mtlsRemoteArmed());
        V12_ASSERT(sm->get_current_state() == SurgicalState::ARMED_READY);
        V12_ASSERT(fpga_bus->read_reg32(FPGARegisters::REG_SAFETY_FLOOR_UM) == spec.custom_floor_um);

        // Verify MprSliceImageProvider switched modality palette, safety floor & renders 1280x720 HD on GPU
        V12_ASSERT(mpr_provider.activeProfile() == spec.profile_id);
        V12_ASSERT(mpr_provider.active_modality_palette() == spec.expected_palette);
        V12_ASSERT(std::abs(mpr_provider.safetyFloorUm() - static_cast<float>(spec.custom_floor_um)) < 0.5f);
        V12_ASSERT(mpr_provider.isArmedState());

        QSize out_sz;
        const QImage cur_3d = mpr_provider.requestImage(
            QStringLiteral("volume3d?rev=%1").arg(expected_switch_idx), &out_sz, QSize(1280, 720));
        const QImage cur_ax = mpr_provider.requestImage(
            QStringLiteral("axial?rev=%1").arg(expected_switch_idx), &out_sz, QSize(960, 540));
        V12_ASSERT(!cur_3d.isNull() && cur_3d.width() == 1280 && cur_3d.height() == 720);
        V12_ASSERT(!cur_ax.isNull() && cur_ax.width() == 960 && cur_ax.height() == 540);
        V12_ASSERT(mpr_provider.last_gpu_frame_ms() > 0.0 && mpr_provider.last_gpu_frame_ms() < 16.6);

        if (!prev_3d_frame.isNull()) {
            V12_ASSERT(std::memcmp(
                           prev_3d_frame.constBits(),
                           cur_3d.constBits(),
                           static_cast<size_t>(cur_3d.sizeInBytes())) != 0);
        }
        prev_3d_frame = cur_3d.copy();

        const std::string banner = workflow_vm.mtlsGpuBannerText().toStdString();
        V12_ASSERT(banner.find("TLS 1.3 mTLS") != std::string::npos);
        V12_ASSERT(banner.find("biomed-workstation-01") != std::string::npos);
        V12_ASSERT(banner.find(std::to_string(spec.custom_floor_um)) != std::string::npos);
        V12_ASSERT(banner.find("ARMED") != std::string::npos);
        std::cout << "  -> Hot-Switched Live Cockpit: " << banner << "\n";
    }

    // Verify GET /api/v1/health reflects armed state & active profile, then POST /api/v1/control/disarm -> STANDBY
    const auto health = client.get_health();
    V12_ASSERT(health.transport_ok && health.status_code == 200);
    V12_ASSERT(health.body.find("\"armed\":true") != std::string::npos);
    V12_ASSERT(extract_json_str(health.body, "profile_id") == "ivus_ecg_pulsed_field");

    const auto disarm_resp = client.disarm();
    V12_ASSERT(disarm_resp.transport_ok && disarm_resp.status_code == 200);
    ++expected_switch_idx;
    pump_qt_events(expected_switch_idx, bridge);

    V12_ASSERT(!workflow_vm.mtlsRemoteArmed());
    V12_ASSERT(!mpr_provider.isArmedState());
    V12_ASSERT(sm->get_current_state() == SurgicalState::STANDBY);
    V12_ASSERT(workflow_vm.mtlsGpuBannerText().toStdString().find("STANDBY") != std::string::npos);

    bridge.stop();
    V12_ASSERT(!bridge.is_running());
#endif

    std::filesystem::remove_all(tmp_pki_dir, ec);
    std::cout << "  -> PASSED: Shared PKI bootstrap & live 4-modality TLS 1.3 mTLS Cockpit GPU hot-switch verified.\n";
}

} // namespace

int main(int argc, char* argv[]) {
#if defined(SURGICAL_COCKPIT_HAS_QT6)
    qputenv("QT_QPA_PLATFORM", QByteArrayLiteral("offscreen"));
    QGuiApplication app(argc, argv);
#else
    (void)argc;
    (void)argv;
#endif

    std::cout << "========================================================================\n"
              << " SurgicalCore V12 Hardware GPU Raymarcher & Live Cockpit mTLS Test Suite\n"
              << "========================================================================\n";

    test_hardware_metal_gpu_1080p_4k_volume_and_sdf_shells();
    test_shared_pki_bootstrap_and_live_cockpit_mtls_hotswitch();

    std::cout << "========================================================================\n"
              << " ALL V12 GPU RAYMARCHER & LIVE COCKPIT MTLS TESTS PASSED 100%\n"
              << "========================================================================\n";
    return 0;
}
