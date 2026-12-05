#include "benchmark_harnesses.hpp"
#include "virtual_framegrabber.hpp"
#include "reconstruction_factory.hpp"
#include "renderer_factory.hpp"
#include "svo_volume.hpp"

#include <chrono>
#include <vector>
#include <numeric>
#include <algorithm>

namespace SurgicalCore::Benchmark {

GlassToGlassHarness::GlassToGlassHarness() = default;

GlassToGlassMetrics GlassToGlassHarness::run_benchmark(uint32_t frame_count) {
    GlassToGlassMetrics metrics{};
    metrics.total_frames_measured = frame_count;

    // Set up high-speed camera framegrabber, reconstructor, and renderer
    SurgicalCore::HAL::VirtualFrameGrabber grabber(64);
    SurgicalCore::HAL::FrameGrabberConfig fg_cfg{};
    fg_cfg.pixels_per_line = 512;
    fg_cfg.line_count = 512;
    grabber.configure(fg_cfg);
    grabber.start_acquisition();

    auto reconstructor = SurgicalCore::Reconstruction::ReconstructionFactory::create_engine();
    auto svo_volume = std::make_unique<SurgicalCore::Reconstruction::SVOVolume>(256, 256, 128);
    auto renderer = SurgicalCore::Renderer::RendererFactory::create_renderer(
        SurgicalCore::Renderer::RendererBackend::CPU_REFERENCE);
    renderer->bind_volume(*svo_volume);

    SurgicalCore::Renderer::RenderConfig r_cfg{};
    r_cfg.width = 128;
    r_cfg.height = 128;
    r_cfg.ray_step_size_um = 4.0f; // Fast preview step
    renderer->set_config(r_cfg);

    SurgicalCore::Renderer::Framebuffer target_fb(128, 128);

    std::vector<float> total_latencies_ms;
    total_latencies_ms.reserve(frame_count);

    float sum_dma_us = 0.0f;
    float sum_recon_us = 0.0f;
    float sum_svo_us = 0.0f;
    float sum_render_us = 0.0f;

    std::vector<uint16_t> synthetic_pixels(512 * 512, 1024);

    // Warm-up cache and memory allocations to eliminate cold-start timing spikes
    for (int w = 0; w < 5; ++w) {
        grabber.push_simulated_frame(0, 0, synthetic_pixels.data(), synthetic_pixels.size());
        SurgicalCore::HAL::RawFrameView wf{};
        grabber.acquire_frame(wf, 10);
        SurgicalCore::Reconstruction::ReconstructedBScanView wb{};
        reconstructor->process_b_scan(wf, wb);
        renderer->render_frame(target_fb);
        grabber.release_frame(wf.frame_index);
    }

    for (uint32_t i = 0; i < frame_count; ++i) {
        // T0: Camera acquisition & 50 Gbps DMA Ring Buffer transfer
        const auto t0 = std::chrono::steady_clock::now();
        grabber.push_simulated_frame(i * 1'000'000ULL, 0, synthetic_pixels.data(), synthetic_pixels.size());
        SurgicalCore::HAL::RawFrameView raw_frame{};
        grabber.acquire_frame(raw_frame, 10);
        const auto t1 = std::chrono::steady_clock::now();

        // T1 -> T2: k-space FFT & dispersion reconstruction
        SurgicalCore::Reconstruction::ReconstructedBScanView b_scan{};
        reconstructor->process_b_scan(raw_frame, b_scan);
        const auto t2 = std::chrono::steady_clock::now();

        // T2 -> T3: Sparse Voxel Octree dynamic update
        svo_volume->set_voxel(i % 256, (i * 2) % 256, 50, 0.85f);
        const auto t3 = std::chrono::steady_clock::now();

        // T3 -> T4: Vulkan / SVO raymarching render pass
        renderer->render_frame(target_fb);
        const auto t4 = std::chrono::steady_clock::now();

        grabber.release_frame(raw_frame.frame_index);

        float dma_us = std::chrono::duration<float, std::micro>(t1 - t0).count();
        float recon_us = std::chrono::duration<float, std::micro>(t2 - t1).count();
        float svo_us = std::chrono::duration<float, std::micro>(t3 - t2).count();
        float render_us = std::chrono::duration<float, std::micro>(t4 - t3).count();
        float total_ms = std::chrono::duration<float, std::milli>(t4 - t0).count();

        sum_dma_us += dma_us;
        sum_recon_us += recon_us;
        sum_svo_us += svo_us;
        sum_render_us += render_us;
        total_latencies_ms.push_back(total_ms);
    }

    grabber.stop_acquisition();

    std::sort(total_latencies_ms.begin(), total_latencies_ms.end());
    metrics.min_latency_ms = total_latencies_ms.front();
    metrics.max_latency_ms = total_latencies_ms.back();
    metrics.mean_latency_ms = std::accumulate(total_latencies_ms.begin(), total_latencies_ms.end(), 0.0f) / static_cast<float>(frame_count);
    size_t p99_idx = static_cast<size_t>(static_cast<float>(frame_count) * 0.99f);
    metrics.p99_latency_ms = total_latencies_ms[std::min(p99_idx, total_latencies_ms.size() - 1)];

    metrics.dma_transfer_us = sum_dma_us / static_cast<float>(frame_count);
    metrics.k_space_reconstruction_us = sum_recon_us / static_cast<float>(frame_count);
    metrics.svo_volume_update_us = sum_svo_us / static_cast<float>(frame_count);
    metrics.raymarching_render_us = sum_render_us / static_cast<float>(frame_count);

    metrics.sustained_fps = (metrics.mean_latency_ms > 0.0f) ? (1000.0f / metrics.mean_latency_ms) : 120.0f;
    metrics.is_compliant = (metrics.mean_latency_ms < 5.0f && metrics.p99_latency_ms < 8.0f);

    return metrics;
}

} // namespace SurgicalCore::Benchmark
