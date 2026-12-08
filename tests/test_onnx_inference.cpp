#include <iostream>
#include <cassert>
#include <vector>
#include <chrono>
#include <numeric>
#include <algorithm>
#include <cmath>
#include <fstream>

#include "ai_factory.hpp"
#include "onnx_inference_engine.hpp"
#include "svo_volume.hpp"

using namespace SurgicalCore::AI;

// Helper to load or generate a realistic 512x512 B-scan slice with a target tumor nest
void generate_test_bscan(uint32_t width, uint32_t height, std::vector<float>& bscan_out) {
    bscan_out.assign(static_cast<size_t>(width) * height, 0.0f);

    std::ifstream bin("models/test_bscan_input.bin", std::ios::binary);
    if (!bin.is_open()) {
        bin.open("../models/test_bscan_input.bin", std::ios::binary);
    }
    if (bin.is_open()) {
        bin.read(reinterpret_cast<char*>(bscan_out.data()), bscan_out.size() * sizeof(float));
        return;
    }

    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            const size_t idx = static_cast<size_t>(y) * width + x;

            if (y < 90) {
                bscan_out[idx] = 0.65f - static_cast<float>(y) * 0.002f;
            } else {
                const float depth_factor = std::exp(-static_cast<float>(y - 90) / 180.0f);
                bscan_out[idx] = 0.38f * depth_factor;
            }

            const float dx = (static_cast<float>(x) - 340.0f) / 90.0f;
            const float dy = (static_cast<float>(y) - 260.0f) / 70.0f;
            const float dist_sq = dx * dx + dy * dy;

            if (dist_sq <= 1.0f) {
                bscan_out[idx] = 0.10f;
            } else if (dist_sq <= 1.08f) {
                bscan_out[idx] = 0.02f;
            }
        }
    }
}

void test_model_loading_and_factory() {
    std::cout << "[Test 1] Testing AIFactory::create_onnx_engine() & Strict Anti-Spoofing Guard...\n";

    // Default engine resolves real 3D ONNX model (models/micro_unet3d_64.onnx) with heuristic fallback disabled
    auto engine = AIFactory::create_onnx_engine();
    assert(engine != nullptr && "AIFactory failed to create ONNX engine!");

    auto* onnx_engine = dynamic_cast<ONNXInferenceEngine*>(engine.get());
    assert(onnx_engine != nullptr && "Engine is not an ONNXInferenceEngine instance!");
#if defined(SURGICAL_CORE_HAS_ONNXRUNTIME)
    assert(onnx_engine->is_model_loaded() && "Default micro_unet3d_64.onnx must load natively!");
    assert(onnx_engine->is_hardware_accelerated() && "ONNX Runtime session must be active!");
#endif

    // Missing model with default allow_heuristic_fallback == false MUST fail closed (refuse inference)
    auto missing_strict = AIFactory::create_onnx_engine("models/nonexistent_missing_model.onnx");
    auto* strict_ptr = dynamic_cast<ONNXInferenceEngine*>(missing_strict.get());
    assert(strict_ptr != nullptr);
    assert(!strict_ptr->is_model_loaded() && !strict_ptr->is_hardware_accelerated());
    std::vector<float> dummy_in(64 * 64, 0.25f);
    std::vector<float> dummy_out(64 * 64, 0.0f);
    assert(!strict_ptr->segment_bscan(dummy_in.data(), 64, 64, dummy_out.data(), nullptr) &&
           "Strict ONNXInferenceEngine must refuse silent SIMD fallback on missing .onnx!");

    std::cout << "  - Engine created successfully.\n";
    std::cout << "  - Target model path: " << onnx_engine->get_model_path() << "\n";
    std::cout << "  - Model loaded: " << (onnx_engine->is_model_loaded() ? "YES" : "NO") << "\n";
    std::cout << "  - Hardware accelerated: " << (onnx_engine->is_hardware_accelerated() ? "YES" : "NO") << "\n";
    std::cout << "[Test 1 PASSED]\n\n";
}

void test_direct_bscan_segmentation() {
    std::cout << "[Test 2] Testing Direct 2D B-Scan Slice Segmentation (Explicit Legacy Fallback Opt-In)...\n";

    auto engine = AIFactory::create_onnx_engine("models/swinunetr_margin_v1.onnx", /*allow_heuristic_fallback=*/true);
    auto* onnx_engine = dynamic_cast<ONNXInferenceEngine*>(engine.get());
    assert(onnx_engine != nullptr);

    constexpr uint32_t width = 512;
    constexpr uint32_t height = 512;
    std::vector<float> bscan_input;
    generate_test_bscan(width, height, bscan_input);

    std::vector<float> tumor_probs(width * height, 0.0f);
    std::vector<TissueClass> tumor_classes(width * height, TissueClass::NORMAL_TISSUE);

    bool ok = onnx_engine->segment_bscan(
        bscan_input.data(),
        width,
        height,
        tumor_probs.data(),
        tumor_classes.data()
    );
    assert(ok && "segment_bscan failed!");

    // Verify tumor probabilities inside tumor lobule vs healthy stroma
    // Center of tumor: (x=340, y=260)
    const size_t tumor_center_idx = 260 * width + 340;
    const float center_prob = tumor_probs[tumor_center_idx];
    const TissueClass center_cls = tumor_classes[tumor_center_idx];

    // Healthy background: (x=100, y=260)
    const size_t background_idx = 260 * width + 100;
    const float bg_prob = tumor_probs[background_idx];

    std::cout << "  - Infiltrative lesion core prob: " << center_prob
              << " | Histology: " << (is_malignant(center_cls) ? "MALIGNANT" : "BENIGN") << "\n";
    std::cout << "  - Healthy stroma background prob: " << bg_prob << "\n";

    assert(center_prob > 0.50f && "Tumor core probability is below clinical threshold (0.50)!");
    assert(is_malignant(center_cls) && "Tumor core failed malignant histology classification!");
    assert(bg_prob < 0.20f && "Healthy tissue falsely classified as tumor!");

    std::cout << "[Test 2 PASSED]\n\n";
}

void test_volume_segmentation_and_clearance() {
    std::cout << "[Test 3] Testing 3D SVOVolume Segmentation, Marching Cubes & 12-Sector Radar...\n";

    auto engine = AIFactory::create_onnx_engine("models/swinunetr_margin_v1.onnx", /*allow_heuristic_fallback=*/true);

    // Construct a multi-slice SVO volume (64 x 64 x 16)
    constexpr uint32_t vw = 64;
    constexpr uint32_t vh = 64;
    constexpr uint32_t vd = 16;
    SurgicalCore::Reconstruction::SVOVolume volume(vw, vh, vd);

    // Place a focal tumor nest in sector 4 (lower right)
    for (uint32_t z = 0; z < vd; ++z) {
        for (uint32_t y = 0; y < vh; ++y) {
            for (uint32_t x = 0; x < vw; ++x) {
                float val = 0.35f; // background
                const float dx = static_cast<float>(x) - 45.0f;
                const float dy = static_cast<float>(y) - 40.0f;
                if (dx * dx + dy * dy < 64.0f) {
                    val = 0.10f; // tumor hypo-reflectivity
                }
                volume.set_voxel(x, y, z, val);
            }
        }
    }

    VoxelProbabilityMap prob_map;
    bool seg_ok = engine->segment_volume(volume, prob_map);
    assert(seg_ok && "segment_volume failed!");

    const auto telemetry = engine->get_telemetry();
    std::cout << "  - Total voxels classified: " << telemetry.total_voxels_classified << "\n";
    std::cout << "  - Tumor voxels detected: " << telemetry.tumor_voxels_detected << "\n";
    std::cout << "  - Volume inference time: " << telemetry.inference_time_ms << " ms\n";
    assert(telemetry.tumor_voxels_detected > 0 && "No tumor voxels detected in test volume!");

    // Extract 3D Polygon Mesh via Marching Cubes
    MarginMesh mesh;
    bool mesh_ok = engine->extract_margin_mesh(prob_map, mesh);
    assert(mesh_ok && "extract_margin_mesh failed!");
    std::cout << "  - Extracted 3D Margin Mesh: " << mesh.vertices.size() << " vertices, "
              << (mesh.indices.size() / 3) << " triangles\n";
    assert(!mesh.vertices.empty() && "Mesh vertices should not be empty!");

    // Audit 12-sector radar clock
    DepthProfile profile;
    bool prof_ok = engine->calculate_depth_profile(prob_map, profile);
    assert(prof_ok && "calculate_depth_profile failed!");

    MarginClearanceReport report;
    bool clear_ok = engine->calculate_margin_clearance(mesh, report);
    assert(clear_ok && "calculate_margin_clearance failed!");
    std::cout << "  - Overall minimum surgical clearance: " << report.overall_min_clearance_um << " um\n";

    // Uncertainty map
    UncertaintyMap uncertainty;
    bool uncert_ok = engine->calculate_uncertainty_map(volume, prob_map, uncertainty);
    assert(uncert_ok && "calculate_uncertainty_map failed!");
    std::cout << "  - Uncertainty entropy calculated across " << uncertainty.total_voxels() << " voxels\n";

    std::cout << "[Test 3 PASSED]\n\n";
}

void benchmark_line_rate_latency() {
    std::cout << "[Test 4] Benchmarking Line-Rate Inference Latency (100 B-scan Slices)...\n";

    auto engine = AIFactory::create_onnx_engine("models/swinunetr_margin_v1.onnx", /*allow_heuristic_fallback=*/true);
    auto* onnx_engine = dynamic_cast<ONNXInferenceEngine*>(engine.get());
    assert(onnx_engine != nullptr);

    constexpr uint32_t width = 512;
    constexpr uint32_t height = 512;
    std::vector<float> bscan_input;
    generate_test_bscan(width, height, bscan_input);

    std::vector<float> tumor_probs(width * height, 0.0f);
    std::vector<TissueClass> tumor_classes(width * height, TissueClass::NORMAL_TISSUE);

    // Warmup
    for (int i = 0; i < 5; ++i) {
        onnx_engine->segment_bscan(bscan_input.data(), width, height, tumor_probs.data(), tumor_classes.data());
    }

    constexpr int num_runs = 100;
    std::vector<double> latencies_ms;
    latencies_ms.reserve(num_runs);

    for (int i = 0; i < num_runs; ++i) {
        // Perturb speckle slightly per frame to simulate live streaming
        bscan_input[100 + i] = 0.5f + static_cast<float>(i % 10) * 0.01f;

        const auto t0 = std::chrono::high_resolution_clock::now();
        onnx_engine->segment_bscan(bscan_input.data(), width, height, tumor_probs.data(), tumor_classes.data());
        const auto t1 = std::chrono::high_resolution_clock::now();

        latencies_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
    }

    std::sort(latencies_ms.begin(), latencies_ms.end());
    const double sum = std::accumulate(latencies_ms.begin(), latencies_ms.end(), 0.0);
    const double mean_ms = sum / num_runs;
    const double min_ms = latencies_ms.front();
    const double max_ms = latencies_ms.back();
    const double p95_ms = latencies_ms[static_cast<size_t>(0.95 * num_runs)];

    std::cout << "  - Number of B-scans processed: " << num_runs << "\n";
    std::cout << "  - Mean latency: " << mean_ms << " ms\n";
    std::cout << "  - Min latency:  " << min_ms << " ms\n";
    std::cout << "  - Max latency:  " << max_ms << " ms\n";
    std::cout << "  - P95 latency:  " << p95_ms << " ms\n";
    std::cout << "  - Clinical line-rate throughput: " << (1000.0 / mean_ms) << " B-scans / sec\n";

    // Verify sub-15ms requirement
    assert(mean_ms < 15.0 && "Mean latency must be under 15 ms for line-rate real-time surgery!");
    std::cout << "  - Target (<15 ms per B-scan): PASSED [VERIFIED]\n";

    std::cout << "[Test 4 PASSED]\n\n";
}

int main() {
    std::cout << "==================================================================\n";
    std::cout << "   SurgicalCore Deep Learning AI Margin Inference Test Suite        \n";
    std::cout << "==================================================================\n\n";

    try {
        test_model_loading_and_factory();
        test_direct_bscan_segmentation();
        test_volume_segmentation_and_clearance();
        benchmark_line_rate_latency();

        std::cout << "==================================================================\n";
        std::cout << "   ALL ONNX INFERENCE ENGINE TESTS PASSED (100% SUCCESS)         \n";
        std::cout << "==================================================================\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "EXCEPTION CAUGHT: " << e.what() << "\n";
        return 1;
    }
}
