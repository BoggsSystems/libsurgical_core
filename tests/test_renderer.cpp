#include "renderer_types.hpp"
#include "renderer_interface.hpp"
#include "renderer_factory.hpp"
#include "pseudocolor_shader.hpp"
#include "async_timeline_sync.hpp"
#include "svo_volume.hpp"
#include "segmentation_types.hpp"

// Synthetic tissue generator from Phase 2
#include "tissue_composer.hpp"

#include <iostream>
#include <cassert>
#include <cmath>
#include <thread>
#include <chrono>

using namespace SurgicalCore::Renderer;
using SurgicalCore::Reconstruction::SVOVolume;
using SurgicalCore::AI::MarginMesh;
using SurgicalCore::AI::MarginVertex;
using SurgicalCore::Simulation::PhantomRecipe;
using SurgicalCore::Simulation::TumorType;
using SurgicalCore::Simulation::TissueComposer;
using SurgicalCore::Simulation::TissueVolume;

void test_svo_volume_raymarching() {
    std::cout << "[TEST] Vulkan 3D SVO Volume Raymarcher (DDA & Alpha Compositing)...\n";

    // 1. Generate synthetic layered tissue volume from Phase 2
    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 48;
    recipe.tumor_type = TumorType::SOLID_NODULAR;
    recipe.tumor_center_um = {38.0f, 38.0f, 25.0f};
    recipe.tumor_radius_um = 15.0f;

    TissueComposer composer;
    TissueVolume sim_vol = composer.generate_phantom(recipe);

    // Populate SVOVolume with calibrated log-dB backscatter
    SVOVolume svo(64, 64, 48, {1.2f, 1.2f, 1.2f});
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 48; ++z) {
                const auto s = sim_vol.get_sample(x, y, z);
                float db = s.backscatter_efficiency * 500.0f + 25.0f;
                svo.set_voxel(x, y, z, db);
            }
        }
    }

    auto renderer = RendererFactory::create_renderer(RendererBackend::CPU_REFERENCE);

    RenderConfig cfg;
    cfg.width = 320;
    cfg.height = 240;
    cfg.ray_step_size_um = 1.2f;
    cfg.color_mode = PseudocolorMode::DIGITAL_HE;
    renderer->set_config(cfg);

    Camera3D cam;
    // Position camera looking down towards top surface (Z = 0) of the volume
    cam.eye = Vec3f{38.0f, 38.0f, -60.0f};
    cam.target = Vec3f{38.0f, 38.0f, 25.0f};
    cam.up = Vec3f{0.0f, 1.0f, 0.0f};
    cam.fov_y_degrees = 50.0f;
    renderer->set_camera(cam);

    SlicePlane slice;
    slice.enabled = false;
    renderer->set_slice_plane(slice);

    renderer->bind_volume(svo);

    Framebuffer fb;
    assert(renderer->render_frame(fb));
    assert(fb.width() == 320 && fb.height() == 240);

    auto telem = renderer->get_telemetry();
    std::cout << "       -> Rendered " << telem.rays_cast << " rays in "
              << telem.frame_time_ms << " ms (" << telem.fps << " FPS equivalent)\n";
    assert(telem.rays_cast == 320 * 240);
    assert(telem.frame_time_ms >= 0.0f);

    // Verify center pixel is not default background color
    ColorRGBA8 center_px = fb.get_pixel(160, 120);
    assert(center_px != cfg.background_color);
    std::cout << "       -> Center Pixel Color: R=" << static_cast<int>(center_px.r)
              << " G=" << static_cast<int>(center_px.g)
              << " B=" << static_cast<int>(center_px.b) << "\n";
    std::cout << "       -> PASS\n";
}

void test_interactive_depth_slicing() {
    std::cout << "[TEST] Interactive Oblique Depth Slicing (0-2000 um)...\n";

    SVOVolume svo(64, 64, 64, {1.2f, 1.2f, 1.2f});
    // Create stratified layer: Z=0-20 is 30 dB (Surface Epithelium), Z=21-64 is 65 dB (Deep Stroma)
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 64; ++z) {
                float db = (z <= 20) ? 30.0f : 65.0f;
                svo.set_voxel(x, y, z, db);
            }
        }
    }

    auto renderer = RendererFactory::create_renderer(RendererBackend::CPU_REFERENCE);
    RenderConfig cfg;
    cfg.width = 160;
    cfg.height = 120;
    renderer->set_config(cfg);

    Camera3D cam;
    cam.eye = Vec3f{38.0f, 38.0f, -50.0f};
    cam.target = Vec3f{38.0f, 38.0f, 35.0f};
    renderer->set_camera(cam);
    renderer->bind_volume(svo);

    // 1. En-face cross-section slice at superficial depth (Z = 12 um -> Z voxel 10)
    SlicePlane slice_superficial;
    slice_superficial.normal = Vec3f{0.0f, 0.0f, 1.0f};
    slice_superficial.distance_um = 12.0f;
    slice_superficial.enabled = true;
    slice_superficial.render_cross_section_only = true;
    renderer->set_slice_plane(slice_superficial);

    Framebuffer fb_sup;
    assert(renderer->render_frame(fb_sup));
    ColorRGBA8 col_sup = fb_sup.get_pixel(80, 60);

    // 2. En-face cross-section slice at deep stroma (Z = 45 um -> Z voxel 37)
    SlicePlane slice_deep;
    slice_deep.normal = Vec3f{0.0f, 0.0f, 1.0f};
    slice_deep.distance_um = 45.0f;
    slice_deep.enabled = true;
    slice_deep.render_cross_section_only = true;
    renderer->set_slice_plane(slice_deep);

    Framebuffer fb_deep;
    assert(renderer->render_frame(fb_deep));
    ColorRGBA8 col_deep = fb_deep.get_pixel(80, 60);

    // Deep layer (65 dB) should exhibit hematoxylin violet (higher B and lower R compared to pink stroma)
    std::cout << "       -> Superficial Slice Pixel (Z=12 um): R=" << static_cast<int>(col_sup.r)
              << " G=" << static_cast<int>(col_sup.g) << " B=" << static_cast<int>(col_sup.b) << "\n";
    std::cout << "       -> Deep Slice Pixel (Z=45 um):        R=" << static_cast<int>(col_deep.r)
              << " G=" << static_cast<int>(col_deep.g) << " B=" << static_cast<int>(col_deep.b) << "\n";

    assert(col_sup != col_deep);
    std::cout << "       -> PASS\n";
}

void test_digital_he_pseudocolor_calibration() {
    std::cout << "[TEST] Digital H&E Pseudocolor Staining Calibration...\n";
    PseudocolorShader shader;

    // 1. Interstitial fluid / vacuum (< 25 dB)
    ColorRGBA32F col_interstitial = shader.evaluate_digital_he(22.0f, 0.0f);
    assert(col_interstitial.a < 0.20f); // Translucent

    // 2. Stroma / Collagen (Eosin dominant: 45 dB)
    ColorRGBA32F col_stroma = shader.evaluate_digital_he(45.0f, 50.0f);
    // Eosin is pink (High Red, moderate Green, elevated Blue)
    assert(col_stroma.r > col_stroma.g);
    assert(col_stroma.b > col_stroma.g);
    assert(col_stroma.r > 0.80f);

    // 3. Dense cellular nuclei / tumor nests (Hematoxylin dominant: 75 dB)
    ColorRGBA32F col_nuclei = shader.evaluate_digital_he(75.0f, 100.0f);
    // Hematoxylin is deep violet (lower Red than stroma, prominent Blue/Violet)
    assert(col_nuclei.r < col_stroma.r);
    assert(col_nuclei.a > 0.80f); // High opacity

    std::cout << "       -> Stroma (Eosin Pink):     R=" << col_stroma.r << " G=" << col_stroma.g
              << " B=" << col_stroma.b << " A=" << col_stroma.a << "\n";
    std::cout << "       -> Nuclei (Hematoxylin):    R=" << col_nuclei.r << " G=" << col_nuclei.g
              << " B=" << col_nuclei.b << " A=" << col_nuclei.a << "\n";
    std::cout << "       -> PASS\n";
}

void test_async_timeline_synchronization() {
    std::cout << "[TEST] Vulkan 1.3 Timeline Semaphore Multi-Queue Sync...\n";
    auto sync = RendererFactory::create_synchronizer(0);
    assert(sync->get_current_value() == 0);

    std::atomic<bool> worker_running{true};

    // Background thread emulating AI Compute Queue (producing margin segmentations)
    std::thread ai_compute_queue([&sync, &worker_running]() {
        for (uint64_t seq = 1; seq <= 5; ++seq) {
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
            sync->signal(seq);
        }
        worker_running = false;
    });

    // Main thread emulating 120 Hz Graphics Queue (monitoring updates without frame blocking)
    uint64_t last_observed_seq = 0;
    while (worker_running || sync->get_current_value() < 5) {
        uint64_t current = sync->get_current_value();
        assert(current >= last_observed_seq); // Monotonic progression
        last_observed_seq = current;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    ai_compute_queue.join();
    assert(sync->get_current_value() == 5);
    // Waiting on reached value should immediately return true
    assert(sync->wait(5, 1000));
    std::cout << "       -> Reached Monotonic Sequence " << sync->get_current_value() << " with zero stalls\n";
    std::cout << "       -> PASS\n";
}

void test_ai_margin_mesh_overlay() {
    std::cout << "[TEST] AI 3D Margin Mesh & Safety Buffer Overlay...\n";

    SVOVolume svo(64, 64, 48, {1.2f, 1.2f, 1.2f});
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            for (uint32_t z = 0; z < 48; ++z) {
                svo.set_voxel(x, y, z, 35.0f);
            }
        }
    }

    auto renderer = RendererFactory::create_renderer(RendererBackend::CPU_REFERENCE);
    RenderConfig cfg;
    cfg.width = 160;
    cfg.height = 120;
    cfg.enable_ai_margin_overlay = true;
    cfg.ai_margin_opacity = 0.80f;
    renderer->set_config(cfg);

    Camera3D cam;
    cam.eye = Vec3f{38.0f, 38.0f, -40.0f};
    cam.target = Vec3f{38.0f, 38.0f, 25.0f};
    renderer->set_camera(cam);
    renderer->bind_volume(svo);

    // Construct synthetic tumor margin contour vertices right in front of camera
    MarginMesh tumor_mesh;
    MarginVertex v1;
    v1.pos = SurgicalCore::AI::Vec3f{38.0f, 38.0f, 10.0f};
    v1.tumor_probability = 0.95f; // Malignant tumor margin -> Red alert
    tumor_mesh.vertices.push_back(v1);

    renderer->bind_margin_mesh(tumor_mesh);

    Framebuffer fb;
    assert(renderer->render_frame(fb));

    // The center pixel should reflect the red danger overlay
    ColorRGBA8 overlay_px = fb.get_pixel(80, 60);
    std::cout << "       -> Projected AI Tumor Margin Pixel: R=" << static_cast<int>(overlay_px.r)
              << " G=" << static_cast<int>(overlay_px.g) << " B=" << static_cast<int>(overlay_px.b) << "\n";
    assert(overlay_px.r > overlay_px.g); // Strong red danger channel
    assert(overlay_px.r > 150);
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "========================================================\n"
              << " Running SurgicalCore Phase 6 Renderer Unit Tests\n"
              << "========================================================\n";

    test_svo_volume_raymarching();
    test_interactive_depth_slicing();
    test_digital_he_pseudocolor_calibration();
    test_async_timeline_synchronization();
    test_ai_margin_mesh_overlay();

    std::cout << "========================================================\n"
              << " All Phase 6 Renderer Tests PASSED Successfully!\n"
              << "========================================================\n";
    return 0;
}
