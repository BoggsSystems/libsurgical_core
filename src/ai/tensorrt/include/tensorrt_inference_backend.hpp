#pragma once

#include "depth_profiler.hpp"
#include "marching_cubes.hpp"
#include "margin_clearance_calculator.hpp"
#include "model_config.hpp"
#include "onnx_container_guard.hpp"
#include "segmentation_interface.hpp"
#include "sliding_window_blender.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace SurgicalCore::AI {

/**
 * @brief Zero-copy NVIDIA DeepStream / Jetson Orin NvBufSurface DMA-BUF descriptor.
 */
struct NvBufSurfaceDmaBufDescriptor {
    int          dmabuf_fd{-1};
    uint32_t     width{0};
    uint32_t     height{0};
    uint32_t     depth{0};
    uint32_t     pitch_bytes{0};
    uint32_t     bytes_per_voxel{sizeof(float)};
    Vec3f        voxel_pitch_um{1.2f, 1.2f, 1.2f};
    const float* mapped_host_ptr{nullptr}; // Host-mapped or Unified Memory pointer when available
    void*        cuda_device_ptr{nullptr}; // CUDA device / EGL mapped pointer on Jetson Orin
};

/**
 * @brief Zero-copy Linux AF_XDP 10GbE SFP+ UMEM ring descriptor.
 */
struct AfXdpUmemDescriptor {
    const uint8_t* umem_base{nullptr};
    size_t         umem_size_bytes{0};
    uint32_t       frame_size{4096};
    uint32_t       headroom_bytes{0};
    int            rx_ring_fd{-1};
    uint32_t       queue_id{0};
    std::string    ifname{"eth0"};
};

struct AfXdpFrameSlice {
    uint64_t umem_offset{0};
    uint32_t length_bytes{0};
};

/**
 * @brief TensorRT cudaGraph capture/replay & WCET statistics.
 * Real Orin SM87 <= 1.8 ms budget verification requires target hardware (IRON-BIRD-VERIFY).
 */
struct CudaGraphWcetStats {
    bool     tensorrt_compiled_in{false};
    bool     tensorrt_hardware_active{false};
    bool     cuda_graph_captured{false};
    bool     orin_sm87_wcet_verified{false}; // true ONLY on real SM87 hardware run with p99 <= 1.8 ms
    float    wcet_budget_ms{1.8f};
    uint64_t graph_replays{0};
    uint64_t cpu_fallback_runs{0};
    double   last_latency_ms{0.0};
    double   min_latency_ms{0.0};
    double   mean_latency_ms{0.0};
    double   p99_latency_ms{0.0};
    double   max_latency_ms{0.0};
};

/**
 * @brief SC-200 Orin TensorRT Zero-Copy Inference Backend.
 *
 * Provides:
 *  - Zero-TOCTOU `OnnxContainerGuard` memory buffer initialization (no file re-open after verification)
 *  - `#ifdef SC_ENABLE_TENSORRT` TensorRT / `cudaGraph` capture & replay + WCET telemetry (`<1.8 ms` SM87 target)
 *  - `NvBufSurface` DMA-BUF zero-copy surface adapter
 *  - `AF_XDP` zero-copy UMEM `"SC10"` 10GbE frame adapter
 *  - Deterministic CPU/ONNX fallback when compiled/run without CUDA/TensorRT
 */
class TensorRtInferenceBackend final : public ISegmentationEngine {
public:
    explicit TensorRtInferenceBackend(const ModelConfig& config = {});
    ~TensorRtInferenceBackend() override;

    TensorRtInferenceBackend(const TensorRtInferenceBackend&) = delete;
    TensorRtInferenceBackend& operator=(const TensorRtInferenceBackend&) = delete;

    bool configure(const ModelConfig& config) override;

    /// Validates `manifest` via `OnnxContainerGuard` and initializes directly from verified RAM bytes (0 TOCTOU).
    bool initialize_from_guarded_onnx(
        const OnnxContainerManifest& manifest,
        ExecutionTargetMode mode,
        std::string& out_reason);

    /// Initializes directly from an already-verified immutable ONNX byte buffer.
    bool initialize_from_verified_buffer(
        std::shared_ptr<const std::vector<uint8_t>> verified_bytes,
        std::string& out_reason);

    /// Captures or refreshes the CUDA execution graph when TensorRT hardware is active.
    bool capture_cuda_graph(std::string& out_reason);

    /// Zero-copy inference directly from an NvBufSurface DMA-BUF descriptor.
    bool infer_from_nvbufsurface(
        const NvBufSurfaceDmaBufDescriptor& surface,
        VoxelProbabilityMap& out_map,
        std::string& out_reason);

    /// Zero-copy ingestion and inference directly from an AF_XDP UMEM `"SC10"` ring frame.
    bool ingest_af_xdp_umem_frame(
        const AfXdpUmemDescriptor& umem,
        const AfXdpFrameSlice& slice,
        VoxelProbabilityMap& out_map,
        std::string& out_reason);

    bool segment_volume(const Reconstruction::SVOVolume& volume, VoxelProbabilityMap& out_map) override;
    bool extract_margin_mesh(const VoxelProbabilityMap& map, MarginMesh& out_mesh) override;
    bool calculate_depth_profile(const VoxelProbabilityMap& map, DepthProfile& out_profile) override;
    bool calculate_uncertainty_map(
        const Reconstruction::SVOVolume& volume,
        const VoxelProbabilityMap& map,
        UncertaintyMap& out_uncertainty) override;
    bool calculate_margin_clearance(
        const MarginMesh& mesh,
        MarginClearanceReport& out_report) override;

    [[nodiscard]] SegmentationTelemetry get_telemetry() const override;
    [[nodiscard]] CudaGraphWcetStats get_wcet_stats() const;
    [[nodiscard]] bool has_verified_model_buffer() const noexcept;
    [[nodiscard]] size_t verified_model_size_bytes() const noexcept;
    [[nodiscard]] bool is_tensorrt_hardware_active() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    mutable std::mutex mutex_;
};

} // namespace SurgicalCore::AI
