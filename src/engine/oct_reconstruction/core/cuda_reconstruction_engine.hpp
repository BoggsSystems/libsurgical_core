#pragma once

#include "reconstruction_interface.hpp"

#include <chrono>
#include <cstdint>
#include <memory>

namespace SurgicalCore::Reconstruction {

/**
 * @brief GPU-accelerated OCT k-space reconstruction engine using fused CUDA kernels and batched 1D cuFFT.
 *
 * Preallocates all device and pinned host buffers in configure() so process_b_scan() performs
 * zero dynamic allocations on the real-time path.
 */
class CUDAReconstructionEngine final : public IOCTReconstructionEngine {
public:
    CUDAReconstructionEngine();
    explicit CUDAReconstructionEngine(const ReconstructionParams& params);
    ~CUDAReconstructionEngine() override;

    CUDAReconstructionEngine(const CUDAReconstructionEngine&) = delete;
    CUDAReconstructionEngine& operator=(const CUDAReconstructionEngine&) = delete;
    CUDAReconstructionEngine(CUDAReconstructionEngine&&) noexcept;
    CUDAReconstructionEngine& operator=(CUDAReconstructionEngine&&) noexcept;

    [[nodiscard]] static bool is_cuda_device_available() noexcept;

    bool configure(const ReconstructionParams& params) override;
    bool process_b_scan(const HAL::RawFrameView& raw_frame, ReconstructedBScanView& out_b_scan) override;
    void reset() override;
    [[nodiscard]] ReconstructionTelemetry get_telemetry() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace SurgicalCore::Reconstruction
