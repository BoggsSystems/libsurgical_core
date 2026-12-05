#pragma once

#include "reconstruction_interface.hpp"
#include "fast_fourier_transform.hpp"
#include "kspace_resampler.hpp"
#include "dispersion_compensator.hpp"
#include "envelope_detector.hpp"

#include <vector>
#include <complex>
#include <memory>
#include <chrono>

namespace SurgicalCore::Reconstruction {

class CPUReconstructionEngine : public IOCTReconstructionEngine {
public:
    CPUReconstructionEngine();
    explicit CPUReconstructionEngine(const ReconstructionParams& params);

    bool configure(const ReconstructionParams& params) override;
    bool process_b_scan(const HAL::RawFrameView& raw_frame, ReconstructedBScanView& out_b_scan) override;
    void reset() override;
    [[nodiscard]] ReconstructionTelemetry get_telemetry() const override;

private:
    ReconstructionParams params_;
    bool configured_{false};

    std::unique_ptr<FastFourierTransform> fft_;
    std::unique_ptr<KSpaceResampler> resampler_;
    std::unique_ptr<DispersionCompensator> dispersion_;
    std::unique_ptr<EnvelopeDetector> envelope_;

    // Apodization window array
    std::vector<float> window_weights_;

    // Pre-allocated scratch buffers to guarantee ZERO dynamic allocation during B-scan processing
    std::vector<float> raw_float_scratch_;
    std::vector<float> resampled_scratch_;
    std::vector<std::complex<float>> complex_scratch_;
    std::vector<float> output_db_;

    // Telemetry
    uint64_t frames_processed_{0};
    double total_latency_ms_{0.0};
    double last_bscan_duration_ms_{0.0};
    std::chrono::steady_clock::time_point start_time_;

    void precompute_window();
    void allocate_scratch_buffers();
};

} // namespace SurgicalCore::Reconstruction
