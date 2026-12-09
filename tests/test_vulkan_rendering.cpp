#include "renderer_types.hpp"
#include "renderer_interface.hpp"
#include "renderer_factory.hpp"
#include "vulkan_renderer.hpp"
#include "vulkan_types.hpp"
#include "pseudocolor_shader.hpp"
#include "async_timeline_sync.hpp"
#include "svo_volume.hpp"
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

void test_vulkan_device_initialization_and_push_constants() {
    std::cout << "[TEST] Vulkan 1.3 Device Initialization & std430 Push Constants...\n";

    VulkanRenderer renderer;
    auto dev_info = renderer.get_device_info();
    std::cout << "       -> Active Compute Device: " << dev_info.device_name << "\n";
    std::cout << "       -> Backend Mode: "
              << (dev_info.backend_mode == Vulkan::ComputeBackendMode::APPLE_METAL_HARDWARE_GPU ? "Apple Metal Hardware GPU Compute" :
                  dev_info.backend_mode == Vulkan::ComputeBackendMode::MOLTENVK_PORTABILITY ? "MoltenVK Portability" :
                  dev_info.backend_mode == Vulkan::ComputeBackendMode::NATIVE_VULKAN_1_3 ? "Native Vulkan 1.3" : "Headless SIMD Fallback")
              << "\n";
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    assert(dev_info.is_native_vulkan_linked);
    assert(dev_info.is_hardware_gpu);
    assert(renderer.is_vulkan_compute_ready());
#elif defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    assert(dev_info.is_hardware_gpu);
#endif
    assert(dev_info.timeline_semaphore_supported);

    // Setup Camera & Config
    Camera3D cam;
    cam.eye = Vec3f{38.0f, 38.0f, -50.0f};
    cam.target = Vec3f{38.0f, 38.0f, 25.0f};
    cam.up = Vec3f{0.0f, 1.0f, 0.0f};
    renderer.set_camera(cam);

    SlicePlane slice;
    slice.normal = Vec3f{0.0f, 0.0f, 1.0f};
    slice.distance_um = 30.0f;
    slice.enabled = true;
    slice.render_cross_section_only = true;
    renderer.set_slice_plane(slice);

    RenderConfig cfg;
    cfg.width = 320;
    cfg.height = 240;
    cfg.ray_step_size_um = 1.2f;
    cfg.color_mode = PseudocolorMode::DIGITAL_HE;
    renderer.set_config(cfg);

    // Encode std430 Push Constants (128 bytes)
    Vulkan::PushConstantBlock pc = renderer.encode_push_constants();
    static_assert(sizeof(Vulkan::PushConstantBlock) == 128, "PushConstantBlock must be exactly 128 bytes");

    assert(std::abs(pc.eye_pos[0] - 38.0f) < 1e-4f);
    assert(std::abs(pc.eye_pos[1] - 38.0f) < 1e-4f);
    assert(std::abs(pc.eye_pos[2] - (-50.0f)) < 1e-4f);
    assert(pc.viewport_width == 320);
    assert(pc.viewport_height == 240);
    assert(pc.slice_enabled == 1);
    assert(pc.slice_cross_section_only == 1);
    assert(std::abs(pc.slice_distance_um - 30.0f) < 1e-4f);

    // Compute Workgroup Dispatch Dimensions (16x16 workgroup)
    auto dispatch = renderer.calculate_dispatch_dimensions();
    assert(dispatch.group_count_x == (320 + 15) / 16); // 20 workgroups
    assert(dispatch.group_count_y == (240 + 15) / 16); // 15 workgroups
    assert(dispatch.group_count_z == 1);
    std::cout << "       -> Compute Dispatch Grid: " << dispatch.group_count_x << " x "
              << dispatch.group_count_y << " x " << dispatch.group_count_z << " workgroups\n";
    std::cout << "       -> PASS\n";
}

void test_vulkan_svo_volume_raymarching() {
    std::cout << "[TEST] Vulkan SVO Volume Raymarching with Digital H&E...\n";

    // Synthetic layered tissue volume with solid nodular lesion
    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 48;
    recipe.tumor_type = TumorType::SOLID_NODULAR;
    recipe.tumor_center_um = {38.0f, 38.0f, 25.0f};
    recipe.tumor_radius_um = 15.0f;

    TissueComposer composer;
    TissueVolume sim_vol = composer.generate_phantom(recipe);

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

    VulkanRenderer renderer;
    RenderConfig cfg;
    cfg.width = 320;
    cfg.height = 240;
    cfg.ray_step_size_um = 1.2f;
    cfg.color_mode = PseudocolorMode::DIGITAL_HE;
    renderer.set_config(cfg);

    Camera3D cam;
    cam.eye = Vec3f{38.0f, 38.0f, -60.0f};
    cam.target = Vec3f{38.0f, 38.0f, 25.0f};
    cam.up = Vec3f{0.0f, 1.0f, 0.0f};
    cam.fov_y_degrees = 50.0f;
    renderer.set_camera(cam);

    SlicePlane slice;
    slice.enabled = false;
    renderer.set_slice_plane(slice);
    renderer.bind_volume(svo);

    Framebuffer fb;
    assert(renderer.render_frame(fb));
    assert(fb.width() == 320 && fb.height() == 240);

    ColorRGBA8 center_px = fb.get_pixel(160, 120);
    assert(center_px != cfg.background_color);
    std::cout << "       -> Rendered Center Pixel: R=" << static_cast<int>(center_px.r)
              << " G=" << static_cast<int>(center_px.g)
              << " B=" << static_cast<int>(center_px.b) << "\n";
    std::cout << "       -> PASS\n";
}

void test_vulkan_marching_cubes_live_surface() {
    std::cout << "[TEST] Live Marching Cubes Iso-Surface Extraction on Volume...\n";

    SVOVolume svo(48, 48, 32, {1.5f, 1.5f, 1.5f});
    // Fill volume with a spherical tumor core (60 dB) inside stroma (35 dB)
    for (uint32_t z = 0; z < 32; ++z) {
        for (uint32_t y = 0; y < 48; ++y) {
            for (uint32_t x = 0; x < 48; ++x) {
                float dx = (static_cast<float>(x) - 24.0f) * 1.5f;
                float dy = (static_cast<float>(y) - 24.0f) * 1.5f;
                float dz = (static_cast<float>(z) - 16.0f) * 1.5f;
                float dist = std::sqrt(dx * dx + dy * dy + dz * dz);

                float db = (dist < 12.0f) ? 65.0f : ((dist < 20.0f) ? 35.0f : 15.0f);
                svo.set_voxel(x, y, z, db);
            }
        }
    }

    VulkanRenderer renderer;
    renderer.bind_volume(svo);

    // Extract Marching Cubes surface at tissue threshold (25 dB) and tumor threshold (50 dB)
    bool extracted = renderer.extract_and_bind_marching_cubes_surface(25.0f, 50.0f);
    assert(extracted);

    const auto& mesh = renderer.get_extracted_surface_mesh();
    std::cout << "       -> Extracted Surface Mesh: " << mesh.vertices.size() << " vertices\n";
    assert(!mesh.vertices.empty());

    // Encode Marching Cubes Push Constants (32 bytes)
    auto mc_pc = renderer.encode_marching_cubes_push_constants(25.0f);
    static_assert(sizeof(Vulkan::MCPushConstants) == 32, "MCPushConstants must be 32 bytes");
    assert(mc_pc.volume_dim_voxels[0] == 48.0f);
    assert(mc_pc.volume_dim_voxels[1] == 48.0f);
    assert(mc_pc.volume_dim_voxels[2] == 32.0f);
    assert(mc_pc.volume_dim_voxels[3] == 25.0f);

    // Render with AI margin overlay enabled
    RenderConfig cfg;
    cfg.width = 160;
    cfg.height = 120;
    cfg.enable_ai_margin_overlay = true;
    cfg.ai_margin_opacity = 0.85f;
    renderer.set_config(cfg);

    Camera3D cam;
    cam.eye = Vec3f{36.0f, 36.0f, -40.0f};
    cam.target = Vec3f{36.0f, 36.0f, 24.0f};
    renderer.set_camera(cam);

    // Bind extracted mesh as margin mesh
    renderer.bind_margin_mesh(mesh);

    Framebuffer fb;
    assert(renderer.render_frame(fb));
    std::cout << "       -> Rendered Viewport with Surface Mesh Overlay successfully\n";
    std::cout << "       -> PASS\n";
}

void test_vulkan_60fps_performance() {
    std::cout << "[TEST] 60 FPS Real-Time Vulkan Viewport Rendering Performance...\n";

    SVOVolume svo(64, 64, 32, {1.2f, 1.2f, 1.2f});
    for (uint32_t z = 0; z < 32; ++z) {
        for (uint32_t y = 0; y < 64; ++y) {
            for (uint32_t x = 0; x < 64; ++x) {
                svo.set_voxel(x, y, z, 35.0f);
            }
        }
    }

    VulkanRenderer renderer;
    RenderConfig cfg;
    cfg.width = 320;
    cfg.height = 240;
    renderer.set_config(cfg);

    Camera3D cam;
    cam.eye = Vec3f{38.0f, 38.0f, -50.0f};
    cam.target = Vec3f{38.0f, 38.0f, 20.0f};
    renderer.set_camera(cam);
    renderer.bind_volume(svo);

    Framebuffer fb;
    // Warmup frame
    renderer.render_frame(fb);

    // Benchmark 10 frames
    float total_ms = 0.0f;
    const int num_frames = 10;
    for (int i = 0; i < num_frames; ++i) {
        renderer.render_frame(fb);
        total_ms += renderer.get_telemetry().frame_time_ms;
    }

    float avg_frame_time_ms = total_ms / num_frames;
    float avg_fps = 1000.0f / avg_frame_time_ms;

    std::cout << "       -> Benchmark: " << avg_frame_time_ms << " ms/frame (" << avg_fps << " FPS equivalent)\n";
    assert(avg_frame_time_ms < 16.67f); // Must satisfy 60 FPS target (< 16.67 ms)
    std::cout << "       -> PASS (Exceeds 60 FPS target)\n";
}

void test_vulkan_timeline_semaphore_multi_queue_sync() {
    std::cout << "[TEST] Vulkan 1.3 Timeline Semaphore Multi-Queue Coordination...\n";

    auto sync = std::make_shared<AsyncTimelineSynchronizer>(0);
    VulkanRenderer renderer(sync);

    assert(renderer.get_synchronizer()->get_current_value() == 0);

    // Emulate background compute queue producing updates
    std::atomic<bool> worker_active{true};
    std::thread compute_worker([&sync, &worker_active]() {
        for (uint64_t step = 1; step <= 8; ++step) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            sync->signal(step);
        }
        worker_active = false;
    });

    // Monitor on render thread
    uint64_t last_seq = 0;
    while (worker_active || sync->get_current_value() < 8) {
        uint64_t cur = sync->get_current_value();
        assert(cur >= last_seq);
        last_seq = cur;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    compute_worker.join();
    assert(sync->get_current_value() == 8);
    assert(sync->wait(8, 500));
    std::cout << "       -> Timeline Semaphore reached sequence " << sync->get_current_value()
              << " without contention or stalls\n";
    std::cout << "       -> PASS\n";
}

void test_vulkan_oblique_depth_slicing() {
    std::cout << "[TEST] Vulkan Oblique Depth Slicing (Planar & Half-Space Clipping)...\n";

    SVOVolume svo(64, 64, 64, {1.2f, 1.2f, 1.2f});
    for (uint32_t z = 0; z < 64; ++z) {
        for (uint32_t y = 0; y < 64; ++y) {
            for (uint32_t x = 0; x < 64; ++x) {
                svo.set_voxel(x, y, z, (z < 25) ? 30.0f : 70.0f);
            }
        }
    }

    VulkanRenderer renderer;
    RenderConfig cfg;
    cfg.width = 160;
    cfg.height = 120;
    renderer.set_config(cfg);

    Camera3D cam;
    cam.eye = Vec3f{38.0f, 38.0f, -50.0f};
    cam.target = Vec3f{38.0f, 38.0f, 35.0f};
    renderer.set_camera(cam);
    renderer.bind_volume(svo);

    // 1. Superficial cut (Z = 15 um)
    SlicePlane superficial_slice;
    superficial_slice.normal = Vec3f{0.0f, 0.0f, 1.0f};
    superficial_slice.distance_um = 15.0f;
    superficial_slice.enabled = true;
    superficial_slice.render_cross_section_only = true;
    renderer.set_slice_plane(superficial_slice);

    Framebuffer fb_sup;
    assert(renderer.render_frame(fb_sup));
    ColorRGBA8 col_sup = fb_sup.get_pixel(80, 60);

    // 2. Deep cut (Z = 50 um)
    SlicePlane deep_slice;
    deep_slice.normal = Vec3f{0.0f, 0.0f, 1.0f};
    deep_slice.distance_um = 50.0f;
    deep_slice.enabled = true;
    deep_slice.render_cross_section_only = true;
    renderer.set_slice_plane(deep_slice);

    Framebuffer fb_deep;
    assert(renderer.render_frame(fb_deep));
    ColorRGBA8 col_deep = fb_deep.get_pixel(80, 60);

    std::cout << "       -> Superficial Cut (Z=15 um): R=" << static_cast<int>(col_sup.r)
              << " G=" << static_cast<int>(col_sup.g) << " B=" << static_cast<int>(col_sup.b) << "\n";
    std::cout << "       -> Deep Cut (Z=50 um):        R=" << static_cast<int>(col_deep.r)
              << " G=" << static_cast<int>(col_deep.g) << " B=" << static_cast<int>(col_deep.b) << "\n";

    assert(col_sup != col_deep);
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "========================================================\n"
              << " Running Vulkan Hardware Raymarching & Meshing Unit Tests\n"
              << "========================================================\n";

    test_vulkan_device_initialization_and_push_constants();
    test_vulkan_svo_volume_raymarching();
    test_vulkan_marching_cubes_live_surface();
    test_vulkan_60fps_performance();
    test_vulkan_timeline_semaphore_multi_queue_sync();
    test_vulkan_oblique_depth_slicing();

    std::cout << "========================================================\n"
              << " All Vulkan Hardware Renderer Unit Tests PASSED!\n"
              << "========================================================\n";
    return 0;
}
