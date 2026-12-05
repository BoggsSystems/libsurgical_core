#include <cassert>
#include <iostream>
#include <vector>
#include <chrono>
#include <thread>
#include <atomic>
#include "streaming_ai_pipeline.hpp"
#include "streaming_volume_buffer.hpp"
#include "streaming_margin_broadcaster.hpp"

using namespace SurgicalCore::AI;

void test_buffer_zero_drop() {
    std::cout << "[TEST] Running test_buffer_zero_drop..." << std::endl;
    const uint32_t W = 64;
    const uint32_t D = 64;
    const uint32_t capacity = 128;
    StreamingVolumeBuffer buffer(W, D, capacity);

    std::vector<float> slice(W * D, 35.0f);
    // Mark a recognizable pattern on slice 10
    slice[0] = 99.0f;

    for (uint32_t y = 0; y < 100; ++y) {
        if (y == 10) slice[0] = 123.4f;
        else slice[0] = 35.0f;

        bool ok = buffer.push_b_scan(y, slice.data(), slice.size(), y * 1000000ULL);
        assert(ok);
    }

    auto tel = buffer.get_telemetry();
    assert(tel.total_slices_received == 100);
    assert(tel.total_slices_dropped == 0);
    assert(buffer.highest_y() == 99);

    // Extract a slab of 16 slices starting at y=8
    std::vector<float> slab(W * D * 16);
    bool ext_ok = buffer.extract_slab(8, 16, slab.data(), slab.size());
    assert(ext_ok);

    // Slice 10 is at relative index (10 - 8) = 2 in the extracted slab
    float val_at_10 = slab[2 * (W * D)];
    assert(val_at_10 == 123.4f);

    std::cout << "  -> test_buffer_zero_drop PASSED" << std::endl;
}

void test_margin_broadcaster_amber_alert() {
    std::cout << "[TEST] Running test_margin_broadcaster_amber_alert..." << std::endl;
    StreamingMarginBroadcaster broadcaster(20.0f); // 20 um threshold

    std::atomic<uint32_t> callback_count{0};
    std::atomic<uint32_t> alert_count{0};
    float last_alert_clearance = 0.0f;

    broadcaster.register_listener([&](const MarginClearanceReport& report, const std::vector<AmberAlertEvent>& alerts) {
        callback_count++;
        (void)report;
        if (!alerts.empty()) {
            alert_count += static_cast<uint32_t>(alerts.size());
            last_alert_clearance = alerts[0].clearance_um;
        }
    });

    // 1. Report with safe clearance (45 um)
    MarginClearanceReport safe_report{};
    safe_report.overall_min_clearance_um = 45.0f;
    safe_report.sector_clearance_um.fill(45.0f);
    safe_report.sector_cleared.fill(true);
    safe_report.sector_amber_warning.fill(false);

    broadcaster.broadcast_report(safe_report);
    assert(callback_count == 1);
    assert(alert_count == 0);

    // 2. Report with breach at 3:00 (14.2 um)
    MarginClearanceReport breach_report{};
    breach_report.overall_min_clearance_um = 14.2f;
    breach_report.sector_clearance_um.fill(50.0f);
    breach_report.sector_clearance_um[2] = 14.2f; // Index 2 is 3:00
    breach_report.sector_amber_warning.fill(false);
    breach_report.sector_amber_warning[2] = true;

    broadcaster.broadcast_report(breach_report);
    assert(callback_count == 2);
    assert(alert_count == 1);
    assert(last_alert_clearance == 14.2f);

    auto tel = broadcaster.get_telemetry();
    assert(tel.total_reports_emitted == 2);
    assert(tel.total_amber_alerts_triggered == 1);
    assert(tel.has_active_alert == true);

    std::cout << "  -> test_margin_broadcaster_amber_alert PASSED" << std::endl;
}

void test_streaming_pipeline_end_to_end() {
    std::cout << "[TEST] Running test_streaming_pipeline_end_to_end..." << std::endl;

    StreamingPipelineConfig cfg{};
    cfg.patch_width = 32;
    cfg.patch_depth = 32;
    cfg.patch_slices_y = 32;
    cfg.stride_y = 16;
    cfg.buffer_capacity_y = 128;
    cfg.amber_alert_threshold_um = 20.0f;
    cfg.model_config.backend = BackendType::TENSORRT_CUDA;

    StreamingAIPipeline pipeline(cfg);
    bool init_ok = pipeline.initialize();
    assert(init_ok);

    std::atomic<uint32_t> reports_received{0};
    pipeline.register_margin_listener([&](const MarginClearanceReport& report, const std::vector<AmberAlertEvent>& alerts) {
        reports_received++;
        (void)report;
        (void)alerts;
    });

    bool start_ok = pipeline.start();
    assert(start_ok);
    assert(pipeline.is_active());

    // Stream 64 B-scans (enough to form multiple sliding slabs)
    std::vector<float> bscan(cfg.patch_width * cfg.patch_depth, 25.0f);
    // Insert simulated tumor in center slices
    for (size_t i = 10 * cfg.patch_depth; i < 20 * cfg.patch_depth; ++i) {
        bscan[i] = 55.0f; // High optical backscatter
    }

    for (uint32_t y = 0; y < 64; ++y) {
        auto now_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        pipeline.push_b_scan(y, bscan.data(), bscan.size(), now_ns);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    pipeline.flush();

    auto tel = pipeline.get_telemetry();
    assert(tel.buffer_telemetry.total_slices_received == 64);
    assert(tel.orchestrator_telemetry.total_patches_processed >= 1);
    assert(reports_received > 0);

    pipeline.stop();
    assert(!pipeline.is_active());

    std::cout << "  -> Patches processed: " << tel.orchestrator_telemetry.total_patches_processed << std::endl;
    std::cout << "  -> Margin reports emitted: " << reports_received << std::endl;
    std::cout << "  -> Mean inference latency: " << tel.orchestrator_telemetry.mean_patch_inference_ms << " ms" << std::endl;
    std::cout << "  -> test_streaming_pipeline_end_to_end PASSED" << std::endl;
}

int main() {
    std::cout << "=== Running Streaming AI Pipeline Test Suite ===" << std::endl;
    test_buffer_zero_drop();
    test_margin_broadcaster_amber_alert();
    test_streaming_pipeline_end_to_end();
    std::cout << "=== All Streaming AI Pipeline Tests PASSED! ===" << std::endl;
    return 0;
}
