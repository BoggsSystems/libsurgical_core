#include "appliance_mtls_daemon.hpp"
#include "appliance_mtls_server.hpp"
#include "cockpit_factory.hpp"
#include "onnx_container_guard.hpp"
#include "procedure_profile_runner.hpp"
#include "safety_factory.hpp"
#include "svo_volume.hpp"
#include "virtual_fpga_bus.hpp"
#include "vulkan_renderer.hpp"

#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
#include "volume_raymarch_spv.hpp"
#include "marching_cubes_spv.hpp"
#endif

#if defined(SURGICAL_COCKPIT_HAS_QT6)
#include <QCoreApplication>
#include <QGuiApplication>
#include "cockpit_mtls_bridge.hpp"
#include "mpr_slice_image_provider.hpp"
#include "qml_safety_viewmodel.hpp"
#include "qml_workflow_viewmodel.hpp"
#endif

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#define CG_ASSERT(cond)                                                                       \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            std::cerr << "[FAIL] " #cond " at " << __FILE__ << ":" << __LINE__ << "\n";       \
            std::exit(1);                                                                     \
        }                                                                                     \
    } while (false)

namespace {

std::string json_escape(const std::string& s) {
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

std::vector<uint32_t> read_spv_words(const std::filesystem::path& path) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    CG_ASSERT(ifs.is_open());
    const std::streamsize size = ifs.tellg();
    CG_ASSERT(size > 16);
    CG_ASSERT((size % 4) == 0);
    ifs.seekg(0, std::ios::beg);
    std::vector<uint32_t> words(static_cast<size_t>(size) / 4U);
    CG_ASSERT(ifs.read(reinterpret_cast<char*>(words.data()), size).good());
    return words;
}

size_t count_differing_pixels(
    const SurgicalCore::Renderer::Framebuffer& a,
    const SurgicalCore::Renderer::Framebuffer& b) {
    CG_ASSERT(a.width() == b.width() && a.height() == b.height());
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

void build_test_volume_and_sdf(
    SurgicalCore::Reconstruction::SVOVolume& out_vol,
    std::vector<float>& out_sdf_xyz,
    uint32_t dim = 64,
    float pitch_um = 100.0f) {
    const float center_um = (static_cast<float>(dim) * pitch_um) * 0.5f;
    const float tumor_radius_um = 750.0f;
    out_sdf_xyz.assign(static_cast<size_t>(dim) * dim * dim, 0.0f);

    for (uint32_t z = 0; z < dim; ++z) {
        for (uint32_t y = 0; y < dim; ++y) {
            for (uint32_t x = 0; x < dim; ++x) {
                const float px = (static_cast<float>(x) + 0.5f) * pitch_um - center_um;
                const float py = (static_cast<float>(y) + 0.5f) * pitch_um - center_um;
                const float pz = (static_cast<float>(z) + 0.5f) * pitch_um - center_um;
                const float r_um = std::sqrt(px * px + py * py + pz * pz);
                out_sdf_xyz[(static_cast<size_t>(z) * dim + y) * dim + x] = r_um - tumor_radius_um;

                float db = 15.0f;
                if (r_um <= tumor_radius_um) {
                    db = 74.0f;
                } else if (r_um <= 2500.0f) {
                    db = 38.0f;
                }
                out_vol.set_voxel(x, y, z, db);
            }
        }
    }
}

void test_spirv_build_artifacts_and_embedded_headers() {
    std::cout << "[Test 1] Build-Time SPIR-V Binaries (.spv magic 0x07230203) & Embedded Headers...\n";
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED) && defined(SURGICAL_RENDERER_SPV_DIR)
    const std::filesystem::path spv_dir(SURGICAL_RENDERER_SPV_DIR);
    const auto rm_words = read_spv_words(spv_dir / "volume_raymarch.comp.spv");
    const auto mc_words = read_spv_words(spv_dir / "marching_cubes.comp.spv");

    CG_ASSERT(rm_words[0] == 0x07230203u);
    CG_ASSERT(mc_words[0] == 0x07230203u);
    CG_ASSERT(rm_words.size() == SurgicalCore::Renderer::Shaders::kVolumeRaymarchSpvWordCount);
    CG_ASSERT(mc_words.size() == SurgicalCore::Renderer::Shaders::kMarchingCubesSpvWordCount);
    CG_ASSERT(std::memcmp(
                  rm_words.data(),
                  SurgicalCore::Renderer::Shaders::kVolumeRaymarchSpv,
                  SurgicalCore::Renderer::Shaders::kVolumeRaymarchSpvByteSize) == 0);
    CG_ASSERT(std::memcmp(
                  mc_words.data(),
                  SurgicalCore::Renderer::Shaders::kMarchingCubesSpv,
                  SurgicalCore::Renderer::Shaders::kMarchingCubesSpvByteSize) == 0);
    std::cout << "  -> volume_raymarch.comp.spv: " << rm_words.size()
              << " words (magic=0x07230203)\n";
    std::cout << "  -> marching_cubes.comp.spv:  " << mc_words.size()
              << " words (magic=0x07230203)\n";
#else
    std::cout << "  -> SKIPPED (Vulkan SDK not linked on this host)\n";
#endif
}

void test_vulkan_compute_sdf_shells_marching_cubes_and_cpu_fallback() {
    std::cout << "[Test 2] Real Vulkan 1.3 / MoltenVK Compute, 3D d_SDF Shells, Marching Cubes & CPU Fallback Guard...\n";
    using namespace SurgicalCore::Renderer;
    using SurgicalCore::Reconstruction::SVOVolume;

    VulkanRenderer renderer;
    const auto info = renderer.get_device_info();
    std::cout << "  -> Device: " << info.device_name << "\n";

#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    CG_ASSERT(renderer.is_native_vulkan_linked());
    CG_ASSERT(info.is_native_vulkan_linked);
    CG_ASSERT(info.is_hardware_gpu);
    CG_ASSERT(renderer.is_vulkan_compute_ready());
#endif

    constexpr uint32_t kDim = 64;
    constexpr float kPitchUm = 100.0f;
    SVOVolume vol(kDim, kDim, kDim, {kPitchUm, kPitchUm, kPitchUm});
    std::vector<float> sdf_xyz;
    build_test_volume_and_sdf(vol, sdf_xyz, kDim, kPitchUm);

    Camera3D cam{};
    cam.target = {3200.0f, 3200.0f, 3200.0f};
    cam.eye = {7000.0f, 1000.0f, -4800.0f};
    cam.up = {0.0f, -1.0f, 0.0f};
    cam.fov_y_degrees = 42.0f;

    SlicePlane slice{};
    slice.enabled = false;

    RenderConfig cfg{};
    cfg.width = 1280;
    cfg.height = 720;
    cfg.ray_step_size_um = 55.0f;
    cfg.max_steps_per_ray = 160;
    cfg.enable_ai_margin_overlay = true;
    cfg.background_color = ColorRGBA8{8, 15, 30, 255};

    renderer.set_camera(cam);
    renderer.set_slice_plane(slice);
    renderer.set_config(cfg);
    renderer.bind_volume(vol);
    CG_ASSERT(renderer.bind_sdf_volume(sdf_xyz.data(), kDim, kDim, kDim, 1ULL));
    renderer.set_modality_palette(0U);
    renderer.set_sdf_warn_band_um(250.0f);
    renderer.set_sdf_shell_params(450.0f, 1200.0f, true, 0.25f);

    Framebuffer fb1;
    CG_ASSERT(renderer.render_frame(fb1));
    CG_ASSERT(fb1.width() == 1280 && fb1.height() == 720);
    CG_ASSERT(fb1.get_pixel(640, 360) != cfg.background_color);
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    CG_ASSERT(renderer.vulkan_dispatch_count() == 1ULL);
#endif

    // Verify 3D d_SDF shell radius + breach + modality palette update changes GPU output
    renderer.set_modality_palette(2U);
    renderer.set_sdf_shell_params(1450.0f, 400.0f, true, 0.75f);
    Framebuffer fb2;
    CG_ASSERT(renderer.render_frame(fb2));
    const size_t delta_px = count_differing_pixels(fb1, fb2);
    std::cout << "  -> Vulkan 1280x720 Modality+SDF Shell Pixel Delta: " << delta_px << " px\n";
    CG_ASSERT(delta_px > 10000U);

    // GPU Marching Cubes extraction
    CG_ASSERT(renderer.extract_and_bind_marching_cubes_surface(25.0f, 50.0f));
    const auto& mesh = renderer.get_extracted_surface_mesh();
    CG_ASSERT(!mesh.vertices.empty());
    CG_ASSERT((mesh.vertices.size() % 3U) == 0U);
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    CG_ASSERT(renderer.vulkan_marching_cubes_dispatch_count() == 1ULL);
#endif
    std::cout << "  -> GPU Marching Cubes Vertices: " << mesh.vertices.size() << "\n";

    // Explicit CPU-SIMD Fallback Guard verification
    const uint64_t vk_rm_before = renderer.vulkan_dispatch_count();
    const uint64_t vk_mc_before = renderer.vulkan_marching_cubes_dispatch_count();
    renderer.set_backend_mode(Vulkan::ComputeBackendMode::HEADLESS_SIMD_FALLBACK);

    RenderConfig cpu_cfg = cfg;
    cpu_cfg.width = 160;
    cpu_cfg.height = 120;
    cpu_cfg.enable_ai_margin_overlay = false;
    renderer.set_config(cpu_cfg);

    Framebuffer fb_cpu;
    CG_ASSERT(renderer.render_frame(fb_cpu));
    CG_ASSERT(fb_cpu.get_pixel(80, 60) != cpu_cfg.background_color);
    CG_ASSERT(renderer.extract_and_bind_marching_cubes_surface(25.0f, 50.0f));
    CG_ASSERT(!renderer.get_extracted_surface_mesh().vertices.empty());
    CG_ASSERT(renderer.vulkan_dispatch_count() == vk_rm_before);
    CG_ASSERT(renderer.vulkan_marching_cubes_dispatch_count() == vk_mc_before);
    std::cout << "  -> PASSED: Vulkan compute + CPU-SIMD fallback guard verified.\n";
}

std::string build_signed_deploy_envelope(
    const std::string& profile_id,
    const std::string& signoff_id,
    uint32_t floor_um,
    const SurgicalCore::ApplianceDaemon::MtlsTestPkiBundle& pki) {
    const std::string prof_json =
        SurgicalCore::Benchmark::ProcedureProfileRunner::embedded_canonical_profile_json(profile_id);
    CG_ASSERT(!prof_json.empty());

    const std::string kOnnxSha =
        "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e";
    const std::string payload_sha =
        SurgicalCore::AI::OnnxContainerGuard::compute_buffer_sha256_hex(
            reinterpret_cast<const uint8_t*>(prof_json.data()), prof_json.size());
    const std::string manifest_sig =
        SurgicalCore::AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
            kOnnxSha, signoff_id, pki.workstation_client_privkey_pem);
    CG_ASSERT(!manifest_sig.empty());

    std::ostringstream req;
    req << "{"
        << "\"cart_id\":\"CART-SPIRV-01\","
        << "\"profile_id\":\"" << profile_id << "\","
        << "\"execution_target_mode\":\"VIRTUAL_HIL\","
        << "\"auto_arm\":true,"
        << "\"safety_floor_um\":" << floor_um << ","
        << "\"payload_sha256_hex\":\"" << payload_sha << "\","
        << "\"ai_manifest_ecdsa_sig_hex\":\"" << manifest_sig << "\","
        << "\"signer_cert_pem\":\"" << json_escape(pki.workstation_client_cert_pem) << "\","
        << "\"payload_json\":\"" << json_escape(prof_json) << "\""
        << "}";
    return req.str();
}

void test_cockpit_bundle_embedded_mtls_v2_hot_reload() {
    std::cout << "[Test 3] CockpitBundle + Embedded TLS 1.3 mTLS v2.0 Hot-Reload (Modality, Badges, 3D d_SDF Shells)...\n";
    using namespace SurgicalCore::Cockpit;
    using namespace SurgicalCore::Safety;
    using namespace SurgicalCore::HAL;
    using namespace SurgicalCore::Renderer;
    using namespace SurgicalCore::ApplianceDaemon;

    const std::string tmp_pki_dir =
        (std::filesystem::temp_directory_path() /
         ("sc_cockpit_spirv_mtls_" + std::to_string(static_cast<long long>(::getpid()))))
            .string();
    std::error_code ec;
    std::filesystem::remove_all(tmp_pki_dir, ec);

    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto renderer = std::make_shared<VulkanRenderer>();

    constexpr uint32_t kDim = 64;
    constexpr float kPitchUm = 100.0f;
    SurgicalCore::Reconstruction::SVOVolume vol(kDim, kDim, kDim, {kPitchUm, kPitchUm, kPitchUm});
    std::vector<float> sdf_xyz;
    build_test_volume_and_sdf(vol, sdf_xyz, kDim, kPitchUm);

    Camera3D cam{};
    cam.target = {3200.0f, 3200.0f, 3200.0f};
    cam.eye = {7000.0f, 1000.0f, -4800.0f};
    cam.up = {0.0f, -1.0f, 0.0f};
    cam.fov_y_degrees = 42.0f;
    RenderConfig cfg{};
    cfg.width = 640;
    cfg.height = 480;
    cfg.ray_step_size_um = 55.0f;
    cfg.max_steps_per_ray = 160;
    cfg.enable_ai_margin_overlay = true;
    cfg.background_color = ColorRGBA8{8, 15, 30, 255};
    renderer->set_camera(cam);
    renderer->set_slice_plane(SlicePlane{.enabled = false});
    renderer->set_config(cfg);
    renderer->bind_volume(vol);
    CG_ASSERT(renderer->bind_sdf_volume(sdf_xyz.data(), kDim, kDim, kDim, 1ULL));

    std::string start_err;
    auto bundle = create_cockpit_with_mtls(sm, watchdog, renderer, true, 0U, tmp_pki_dir, &start_err, fpga_bus);
    auto srv = std::dynamic_pointer_cast<ApplianceMtlsServer>(bundle.mtls_server);
    CG_ASSERT(srv != nullptr);
    CG_ASSERT(srv->is_running());
    CG_ASSERT(srv->bound_port() > 0U);

    const auto& pki = srv->pki_bundle();

    // Negative check: Rogue-CA client rejected
    {
        ApplianceMtlsClientConfig rogue_cfg{};
        rogue_cfg.host = "127.0.0.1";
        rogue_cfg.port = srv->bound_port();
        rogue_cfg.root_ca_cert_pem = pki.root_ca_cert_pem;
        rogue_cfg.client_cert_pem = pki.rogue_client_cert_pem;
        rogue_cfg.client_privkey_pem = pki.rogue_client_privkey_pem;
        ApplianceMtlsClient rogue_client(rogue_cfg);
        const auto r = rogue_client.get_health();
        CG_ASSERT(!r.transport_ok);
    }

    ApplianceMtlsClientConfig cli_cfg{};
    cli_cfg.host = "127.0.0.1";
    cli_cfg.port = srv->bound_port();
    cli_cfg.root_ca_cert_pem = pki.root_ca_cert_pem;
    cli_cfg.client_cert_pem = pki.workstation_client_cert_pem;
    cli_cfg.client_privkey_pem = pki.workstation_client_privkey_pem;
    ApplianceMtlsClient client(cli_cfg);

    // Profile 1: OCT + Laser (palette 0, floor 350 um)
    const std::string env1 = build_signed_deploy_envelope(
        "oct_laser_microablation", "RUO-BENCHMARK-OCT-01", 350U, pki);
    const auto resp1 = client.deploy_and_arm(env1);
    CG_ASSERT(resp1.transport_ok && resp1.status_code == 200);
    CG_ASSERT(resp1.tls_version == "TLSv1.3");

    const auto st1 = bundle.workflow_service->get_active_profile_state();
    CG_ASSERT(st1.profile_id == "oct_laser_microablation");
    CG_ASSERT(st1.indication_id == "oct_laser_microablation");
    CG_ASSERT(st1.specialty == "Cutaneous & Microsurgical Oncology");
    CG_ASSERT(st1.schema_version == "2.0.0");
    CG_ASSERT(st1.badge == "OCT-LSR");
    CG_ASSERT(!st1.display_name.empty());
    CG_ASSERT(st1.safety_floor_badge == "SAF-01 FLOOR 350 um");
    CG_ASSERT(st1.preflight_checks.size() >= 4U);
    CG_ASSERT(renderer->modality_palette() == 0U);
    CG_ASSERT(std::abs(renderer->safety_floor_um() - 350.0f) < 0.5f);

    Framebuffer fb1;
    CG_ASSERT(renderer->render_frame(fb1));

    // Profile 2: Fluorescence + Robot (palette 2, floor 1400 um) hot-reloaded in place without restart
    const std::string env2 = build_signed_deploy_envelope(
        "fluorescence_robot_resection", "RUO-BENCHMARK-ROBO-01", 1400U, pki);
    const auto resp2 = client.deploy_and_arm(env2);
    CG_ASSERT(resp2.transport_ok && resp2.status_code == 200);
    CG_ASSERT(resp2.tls_version == "TLSv1.3");

    const auto st2 = bundle.workflow_service->get_active_profile_state();
    CG_ASSERT(st2.profile_id == "fluorescence_robot_resection");
    CG_ASSERT(st2.indication_id == "fluorescence_robot_resection");
    CG_ASSERT(st2.specialty == "Fluorescence-Guided Robotic Oncology");
    CG_ASSERT(st2.schema_version == "2.0.0");
    CG_ASSERT(st2.badge == "FL-ROBO");
    CG_ASSERT(st2.safety_floor_badge == "SAF-01 FLOOR 1400 um");
    CG_ASSERT(st2.preflight_checks != st1.preflight_checks);
    CG_ASSERT(bundle.workflow_service->get_profile_reload_count() >= 2ULL);
    CG_ASSERT(renderer->modality_palette() == 2U);
    CG_ASSERT(std::abs(renderer->safety_floor_um() - 1400.0f) < 0.5f);

    Framebuffer fb2;
    CG_ASSERT(renderer->render_frame(fb2));
    const size_t reload_delta_px = count_differing_pixels(fb1, fb2);
    std::cout << "  -> Hot-Reload Frame Pixel Delta (OCT 350um -> 5ALA 1400um): "
              << reload_delta_px << " px\n";
    CG_ASSERT(reload_delta_px > 10000U);

    srv->stop();
    CG_ASSERT(!srv->is_running());

#if defined(SURGICAL_COCKPIT_HAS_QT6)
    // Also verify QmlWorkflowViewModel + CockpitLiveMtlsBridge + MprSliceImageProvider v2.0 hot-reload
    {
        auto q_fpga = std::make_shared<VirtualFPGABus>();
        auto q_sm = SafetyFactory::create_state_machine(q_fpga);
        auto q_wd = SafetyFactory::create_motion_watchdog();
        auto q_bundle = CockpitFactory::create_cockpit(q_sm, q_wd);

        QmlWorkflowViewModel wf_vm(q_bundle.workflow_service, q_bundle.worklist_service, q_bundle.auth_service);
        QmlSafetyViewModel safety_vm(q_bundle.safety_service);
        MprSliceImageProvider mpr("oct_laser_microablation");
        if (auto* wf_srv = dynamic_cast<SurgicalWorkflowService*>(q_bundle.workflow_service.get())) {
            wf_srv->attach_renderer(mpr.vulkan_renderer());
        }

        CockpitLiveMtlsBridge bridge(wf_vm, safety_vm, &mpr, q_sm, q_fpga, q_wd);
        bridge.set_workflow_service(q_bundle.workflow_service);
        std::string b_err;
        CG_ASSERT(bridge.start(tmp_pki_dir, 0U, b_err));
        CG_ASSERT(bridge.bound_port() > 0U);

        ApplianceMtlsClientConfig b_cli{};
        b_cli.host = "127.0.0.1";
        b_cli.port = bridge.bound_port();
        b_cli.root_ca_cert_pem = bridge.pki_bundle().root_ca_cert_pem;
        b_cli.client_cert_pem = bridge.pki_bundle().workstation_client_cert_pem;
        b_cli.client_privkey_pem = bridge.pki_bundle().workstation_client_privkey_pem;
        ApplianceMtlsClient qt_client(b_cli);

        const auto pump = [&](uint64_t target) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (bridge.applied_hot_switch_count() < target &&
                   std::chrono::steady_clock::now() < deadline) {
                QCoreApplication::processEvents();
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            QCoreApplication::processEvents();
        };

        const auto r1 = qt_client.deploy_and_arm(build_signed_deploy_envelope(
            "oct_laser_microablation", "RUO-BENCHMARK-OCT-01", 400U, bridge.pki_bundle()));
        CG_ASSERT(r1.transport_ok && r1.status_code == 200);
        pump(1ULL);
        CG_ASSERT(wf_vm.indicationBadge() == QStringLiteral("OCT-LSR"));
        CG_ASSERT(wf_vm.specialty() == QStringLiteral("Cutaneous & Microsurgical Oncology"));
        CG_ASSERT(wf_vm.safetyFloorBadge().contains(QStringLiteral("400")));
        CG_ASSERT(wf_vm.preflightChecks().size() >= 4);
        CG_ASSERT(std::abs(mpr.vulkan_renderer()->safety_floor_um() - 400.0f) < 0.5f);

        const auto r2 = qt_client.deploy_and_arm(build_signed_deploy_envelope(
            "ultrasound_hifu_ablation", "RUO-BENCHMARK-HIFU-01", 1250U, bridge.pki_bundle()));
        CG_ASSERT(r2.transport_ok && r2.status_code == 200);
        pump(2ULL);
        CG_ASSERT(wf_vm.indicationBadge() == QStringLiteral("US-HIFU"));
        CG_ASSERT(wf_vm.specialty() == QStringLiteral("Focused Ultrasound Solid-Tumor Ablation"));
        CG_ASSERT(wf_vm.safetyFloorBadge().contains(QStringLiteral("1250")));
        CG_ASSERT(mpr.active_modality_palette() == 1U);
        CG_ASSERT(std::abs(mpr.vulkan_renderer()->safety_floor_um() - 1250.0f) < 0.5f);

        bridge.stop();
    }
#endif

    std::filesystem::remove_all(tmp_pki_dir, ec);
    std::cout << "  -> PASSED: Embedded TLS 1.3 mTLS v2.0 hot-reload verified.\n";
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
              << " SurgicalCore SPIR-V Vulkan 1.3 & Cockpit mTLS Hot-Reload Test Suite\n"
              << "========================================================================\n";

    test_spirv_build_artifacts_and_embedded_headers();
    test_vulkan_compute_sdf_shells_marching_cubes_and_cpu_fallback();
    test_cockpit_bundle_embedded_mtls_v2_hot_reload();

    std::cout << "========================================================================\n"
              << " ALL COCKPIT SPIR-V & MTLS HOT-RELOAD TESTS PASSED!\n"
              << "========================================================================\n";
    return 0;
}
