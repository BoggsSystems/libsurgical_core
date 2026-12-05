#include "cpu_reconstruction_engine.hpp"
#include <cmath>
#include <numbers>
#include <algorithm>

namespace SurgicalCore::Reconstruction {

CPUReconstructionEngine::CPUReconstructionEngine() {
    ReconstructionParams default_params;
    configure(default_params);
}

CPUReconstructionEngine::CPUReconstructionEngine(const ReconstructionParams& params) {
    configure(params);
}

bool CPUReconstructionEngine::configure(const ReconstructionParams& params) {
    params_ = params;

    fft_ = std::make_unique<FastFourierTransform>(params_.raw_depth);
    resampler_ = std::make_unique<KSpaceResampler>(
        params_.raw_depth, params_.center_wavelength_nm, params_.bandwidth_nm
    );
    dispersion_ = std::make_unique<DispersionCompensator>(
        params_.raw_depth, resampler_->k_min(), resampler_->k_max(),
        params_.dispersion_a2, params_.dispersion_a3
    );
    envelope_ = std::make_unique<EnvelopeDetector>(params_.min_db, params_.max_db);

    precompute_window();
    allocate_scratch_buffers();

    configured_ = true;
    start_time_ = std::chrono::steady_clock::now();
    return true;
}

void CPUReconstructionEngine::precompute_window() {
    window_weights_.resize(params_.raw_depth);
    const size_t N = params_.raw_depth;

    for (size_t i = 0; i < N; ++i) {
        float w = 1.0f;
        switch (params_.window) {
            case WindowFunction::HANNING:
                w = 0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(N - 1)));
                break;
            case WindowFunction::HAMMING:
                w = 0.54f - 0.46f * std::cos(2.0f * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(N - 1));
                break;
            case WindowFunction::GAUSSIAN: {
                const float x = (static_cast<float>(i) - static_cast<float>(N - 1) * 0.5f) / (params_.gaussian_sigma * static_cast<float>(N - 1) * 0.5f);
                w = std::exp(-0.5f * x * x);
                break;
            }
            case WindowFunction::RECTANGULAR:
            default:
                w = 1.0f;
                break;
        }
        window_weights_[i] = w;
    }
}

void CPUReconstructionEngine::allocate_scratch_buffers() {
    const size_t total_elements = static_cast<size_t>(params_.raw_width) * params_.raw_depth;
    raw_float_scratch_.resize(total_elements, 0.0f);
    resampled_scratch_.resize(total_elements, 0.0f);
    complex_scratch_.resize(total_elements, {0.0f, 0.0f});
    output_db_.resize(total_elements, 0.0f);
}

void CPUReconstructionEngine::reset() {
    frames_processed_ = 0;
    total_latency_ms_ = 0.0;
    last_bscan_duration_ms_ = 0.0;
    start_time_ = std::chrono::steady_clock::now();
}

bool CPUReconstructionEngine::process_b_scan(
    const HAL::RawFrameView& raw_frame,
    ReconstructedBScanView& out_b_scan
) {
    if (!configured_ || !raw_frame.data) {
        return false;
    }

    const auto t_start = std::chrono::high_resolution_clock::now();

    const size_t width = params_.raw_width;
    const size_t depth = params_.raw_depth;
    const size_t total_elements = width * depth;

    // 1. Convert uint16 raw ADC counts to float and apply DC background subtraction
    #pragma omp parallel for schedule(static)
    for (size_t x = 0; x < width; ++x) {
        float dc_accumulator = 0.0f;
        if (params_.enable_dc_subtraction) {
            for (size_t z = 0; z < depth; ++z) {
                dc_accumulator += static_cast<float>(raw_frame.data[z * width + x]);
            }
            dc_accumulator /= static_cast<float>(depth);
        }

        for (size_t z = 0; z < depth; ++z) {
            const size_t idx = z * width + x;
            float val = static_cast<float>(raw_frame.data[idx]) - dc_accumulator;
            // 2. Apodization window
            val *= window_weights_[z];
            raw_float_scratch_[x * depth + z] = val; // Transpose to A-scan contiguous
        }
    }

    // 3. Non-linear k-space resampling: lambda -> uniform k
    if (params_.enable_kspace_resampling) {
        resampler_->resample_batch(raw_float_scratch_.data(), resampled_scratch_.data(), width);
    } else {
        std::copy(raw_float_scratch_.begin(), raw_float_scratch_.end(), resampled_scratch_.begin());
    }

    // 4. Conversion to complex signal & 5. Dispersion compensation
    #pragma omp parallel for schedule(static)
    for (size_t b = 0; b < width; ++b) {
        const size_t offset = b * depth;
        for (size_t z = 0; z < depth; ++z) {
            complex_scratch_[offset + z] = std::complex<float>(resampled_scratch_[offset + z], 0.0f);
        }
        if (params_.enable_dispersion_compensation) {
            dispersion_->compensate_a_scan(complex_scratch_.data() + offset);
        }
    }

    // 6. Batch 1D Fast Fourier Transform (k -> z)
    fft_->transform_batch(complex_scratch_.data(), width, true);

    // 7. Envelope detection & dynamic range decibel mapping
    float min_db = 0.0f;
    float max_db = 0.0f;
    float peak_snr = 0.0f;
    envelope_->detect_db(
        complex_scratch_.data(), output_db_.data(), total_elements,
        min_db, max_db, peak_snr
    );

    const auto t_end = std::chrono::high_resolution_clock::now();
    last_bscan_duration_ms_ = std::chrono::duration<double, std::milli>(t_end - t_start).count();
    total_latency_ms_ += last_bscan_duration_ms_;
    frames_processed_++;

    // Populate output view
    out_b_scan.frame_index = raw_frame.frame_index;
    out_b_scan.timestamp_ns = raw_frame.timestamp_ns;
    out_b_scan.width = static_cast<uint32_t>(width);
    out_b_scan.depth = static_cast<uint32_t>(depth);
    out_b_scan.db_reflectivity = output_db_.data();
    out_b_scan.total_voxels = total_elements;
    out_b_scan.peak_snr_db = peak_snr;
    out_b_scan.min_val_db = min_db;
    out_b_scan.max_val_db = max_db;

    return true;
}

ReconstructionTelemetry CPUReconstructionEngine::get_telemetry() const {
    ReconstructionTelemetry t;
    t.frames_processed = frames_processed_;
    t.last_bscan_duration_ms = last_bscan_duration_ms_;
    t.average_latency_ms = (frames_processed_ > 0) ? (total_latency_ms_ / frames_processed_) : 0.0;

    const auto now = std::chrono::steady_clock::now();
    const double elapsed_sec = std::chrono::duration<double>(now - start_time_).count();
    t.throughput_fps = (elapsed_sec > 0.001) ? (frames_processed_ / elapsed_sec) : 0.0;
    return t;
}

} // namespace SurgicalCore::Reconstruction
