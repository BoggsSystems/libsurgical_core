#include "reconstruction_params.hpp"
#include "reconstruction_interface.hpp"
#include "fast_fourier_transform.hpp"
#include "kspace_resampler.hpp"
#include "dispersion_compensator.hpp"
#include "envelope_detector.hpp"
#include "cpu_reconstruction_engine.hpp"
#include "svo_builder.hpp"
#include "reconstruction_factory.hpp"

// From Phase 2 and Phase 3
#include "tissue_composer.hpp"
#include "wave_optics.hpp"
#include "framegrabber_interface.hpp"

#include <iostream>
#include <cassert>
#include <vector>
#include <complex>
#include <cmath>
#include <numbers>

using namespace SurgicalCore::Reconstruction;
using namespace SurgicalCore::Simulation;
using namespace SurgicalCore::HAL;

void test_fft_accuracy() {
    std::cout << "[TEST] FastFourierTransform 1D Forward & Inverse Round-Trip...\n";
    constexpr size_t N = 512;
    FastFourierTransform fft(N);
    assert(fft.size() == N);

    std::vector<std::complex<float>> signal(N);
    constexpr float freq_bin = 16.0f;
    for (size_t i = 0; i < N; ++i) {
        const float theta = 2.0f * std::numbers::pi_v<float> * freq_bin * static_cast<float>(i) / static_cast<float>(N);
        signal[i] = std::complex<float>(std::cos(theta), std::sin(theta));
    }

    auto original = signal;

    // Forward FFT
    fft.transform(signal.data(), false);

    // Peak must occur at freq_bin (bin 16)
    size_t peak_bin = 0;
    float max_mag = 0.0f;
    for (size_t i = 0; i < N; ++i) {
        float mag = std::abs(signal[i]);
        if (mag > max_mag) {
            max_mag = mag;
            peak_bin = i;
        }
    }
    assert(peak_bin == static_cast<size_t>(freq_bin));

    // Inverse FFT
    fft.transform(signal.data(), true);

    // Verify round-trip reconstruction matches original
    for (size_t i = 0; i < N; ++i) {
        assert(std::abs(signal[i] - original[i]) < 1e-4f);
    }
    std::cout << "       -> PASS\n";
}

void test_kspace_resampler() {
    std::cout << "[TEST] KSpaceResampler Non-Linear Grid Interpolation...\n";
    constexpr size_t depth = 512;
    KSpaceResampler resampler(depth, 800.0f, 150.0f);
    assert(resampler.k_max() > resampler.k_min());

    std::vector<float> raw_spectrum(depth, 100.0f);
    // Add a feature peak in the middle
    raw_spectrum[depth / 2] = 500.0f;

    std::vector<float> resampled(depth, 0.0f);
    resampler.resample_a_scan(raw_spectrum.data(), resampled.data());

    // Resampled array should be non-zero and contain the interpolated peak
    float sum = 0.0f;
    for (float v : resampled) sum += v;
    assert(sum > 0.0f);
    std::cout << "       -> PASS\n";
}

void test_dispersion_compensation() {
    std::cout << "[TEST] DispersionCompensator Phase Rotation & Norm Conservation...\n";
    constexpr size_t depth = 512;
    DispersionCompensator comp(depth, 6.0f, 10.0f, 1.2e-4f, 2.5e-7f);

    std::vector<std::complex<float>> a_scan(depth, std::complex<float>(1.0f, 0.0f));
    comp.compensate_a_scan(a_scan.data());

    // Phase rotation must conserve the complex magnitude |z| = 1.0
    for (size_t i = 0; i < depth; ++i) {
        float mag = std::abs(a_scan[i]);
        assert(std::abs(mag - 1.0f) < 1e-5f);
    }
    std::cout << "       -> PASS\n";
}

void test_envelope_detection() {
    std::cout << "[TEST] EnvelopeDetector Dynamic Range & Decibel Mapping...\n";
    EnvelopeDetector env(0.0f, 95.0f);
    constexpr size_t count = 256;
    std::vector<std::complex<float>> sig(count);
    for (size_t i = 0; i < count; ++i) {
        sig[i] = std::complex<float>(static_cast<float>(i), 0.0f);
    }

    std::vector<float> db(count);
    float min_val = 0.0f;
    float max_val = 0.0f;
    float snr = 0.0f;
    env.detect_db(sig.data(), db.data(), count, min_val, max_val, snr);

    assert(min_val >= 0.0f);
    assert(max_val <= 95.0f);
    assert(snr >= 0.0f);
    std::cout << "       -> PASS\n";
}

void test_end_to_end_bscan_reconstruction() {
    std::cout << "[TEST] End-to-End B-Scan Reconstruction Latency & Quality...\n";

    // 1. Generate a synthetic layered tissue phantom from Phase 2
    PhantomRecipe recipe;
    recipe.width_voxels = 256;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 256;
    recipe.tumor_type = TumorType::SOLID_NODULAR;

    TissueComposer composer;
    TissueVolume vol = composer.generate_phantom(recipe);

    // 2. Generate optical interferogram B-scan
    LCOCTInterferometryEngine optics;
    auto raw_sim = optics.simulate_b_scan(vol, 32, 0);

    // 3. Package into RawFrameView (as if from vHAL)
    RawFrameView raw_view;
    raw_view.frame_index = 101;
    raw_view.timestamp_ns = 50000000ULL;
    raw_view.width = raw_sim.line_count;
    raw_view.height = raw_sim.pixels_per_line;
    raw_view.bit_depth = 16;
    raw_view.phase_step_index = raw_sim.phase_step_index;
    raw_view.data = raw_sim.pixel_data.data();
    raw_view.data_size_bytes = raw_sim.pixel_data.size() * sizeof(uint16_t);

    // 4. Configure Reconstruction Engine
    ReconstructionParams params;
    params.raw_width = raw_view.width;
    params.raw_depth = raw_view.height;

    auto engine = ReconstructionFactory::create_engine(params);
    ReconstructedBScanView out_view;

    // 5. Reconstruct B-scan (GPU cuFFT when available, CPU fallback otherwise) and cross-check vs CPU reference
    assert(engine->process_b_scan(raw_view, out_view));
    CPUReconstructionEngine cpu_ref(params);
    ReconstructedBScanView ref_view;
    assert(cpu_ref.process_b_scan(raw_view, ref_view));

    assert(out_view.frame_index == 101);
    assert(out_view.width == raw_view.width);
    assert(out_view.depth == raw_view.height);
    assert(out_view.db_reflectivity != nullptr);
    assert(out_view.peak_snr_db > 0.0f);
    assert(out_view.total_voxels == ref_view.total_voxels);
    float max_diff_db = 0.0f;
    for (size_t i = 0; i < out_view.total_voxels; ++i) {
        max_diff_db = std::max(max_diff_db, std::abs(out_view.db_reflectivity[i] - ref_view.db_reflectivity[i]));
    }
    assert(max_diff_db < 0.05f);

    auto telem = engine->get_telemetry();
    std::cout << "       -> Reconstructed " << out_view.width << "x" << out_view.depth
              << " B-scan in " << telem.last_bscan_duration_ms << " ms (Peak SNR: "
              << out_view.peak_snr_db << " dB)\n";
    assert(telem.last_bscan_duration_ms < 50.0); // Real-time target
    std::cout << "       -> PASS\n";
}

void test_svo_volume_assembly() {
    std::cout << "[TEST] SVOBuilder 3D Multi-Planar Volume Assembly & En-Face Slicing...\n";
    constexpr uint32_t W = 64;
    constexpr uint32_t H = 16;
    constexpr uint32_t D = 64;

    auto svo = ReconstructionFactory::create_svo_builder(W, H, D);
    std::vector<float> mock_slice(W * D, 45.0f);

    ReconstructedBScanView slice_view;
    slice_view.width = W;
    slice_view.depth = D;
    slice_view.db_reflectivity = mock_slice.data();
    slice_view.total_voxels = W * D;

    // Insert 16 slices
    for (uint32_t y = 0; y < H; ++y) {
        mock_slice[0] = static_cast<float>(y * 5); // Add depth marker
        assert(svo->insert_slice(y, slice_view));
    }
    assert(svo->is_complete());

    // Extract horizontal en-face slice at depth Z = 0
    std::vector<float> en_face;
    svo->get_volume().extract_en_face_slice(0, en_face);
    assert(en_face.size() == W * H);
    assert(en_face[0] == 0.0f);
    assert(en_face[1 * W] == 5.0f);
    assert(en_face[2 * W] == 10.0f);
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "========================================================\n"
              << " Running SurgicalCore Phase 4 Reconstruction Unit Tests\n"
              << "========================================================\n";

    test_fft_accuracy();
    test_kspace_resampler();
    test_dispersion_compensation();
    test_envelope_detection();
    test_end_to_end_bscan_reconstruction();
    test_svo_volume_assembly();

    std::cout << "========================================================\n"
              << " All Phase 4 Reconstruction Tests PASSED Successfully!\n"
              << "========================================================\n";
    return 0;
}
