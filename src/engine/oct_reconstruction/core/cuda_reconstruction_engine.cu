#include "cuda_reconstruction_engine.hpp"
#include "dispersion_compensator.hpp"
#include "kspace_resampler.hpp"

#include <cuda_runtime.h>
#include <cufft.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace SurgicalCore::Reconstruction {

namespace {

constexpr float kPiF = 3.14159265358979323846f;

struct ReconstructionStatsGpu {
    float min_db;
    float max_db;
    float noise_sum;
    uint32_t noise_count;
};

__device__ __forceinline__ void atomic_min_float(float* addr, float val) {
    int* addr_as_i = reinterpret_cast<int*>(addr);
    int old = *addr_as_i;
    int assumed;
    do {
        assumed = old;
        if (__int_as_float(assumed) <= val) {
            break;
        }
        old = atomicCAS(addr_as_i, assumed, __float_as_int(val));
    } while (assumed != old);
}

__device__ __forceinline__ void atomic_max_float(float* addr, float val) {
    int* addr_as_i = reinterpret_cast<int*>(addr);
    int old = *addr_as_i;
    int assumed;
    do {
        assumed = old;
        if (__int_as_float(assumed) >= val) {
            break;
        }
        old = atomicCAS(addr_as_i, assumed, __float_as_int(val));
    } while (assumed != old);
}

/**
 * @brief One block per A-scan x in [0, width): DC subtraction, apodization window,
 * transpose to A-scan contiguous layout, k-space linear resampling, and dispersion phase rotation.
 */
__global__ void k_oct_preprocess_kspace_dispersion(
    const uint16_t* __restrict__ raw_u16,
    float* __restrict__ ascan_float,
    cufftComplex* __restrict__ complex_out,
    const float* __restrict__ window,
    const uint32_t* __restrict__ low_idx,
    const float* __restrict__ frac_w,
    const cufftComplex* __restrict__ phasors,
    uint32_t width,
    uint32_t depth,
    bool enable_dc_sub,
    bool enable_kspace,
    bool enable_dispersion
) {
    const uint32_t x = blockIdx.x;
    if (x >= width) {
        return;
    }

    __shared__ float s_sum[256];
    float local_sum = 0.0f;
    if (enable_dc_sub) {
        for (uint32_t z = threadIdx.x; z < depth; z += blockDim.x) {
            local_sum += static_cast<float>(raw_u16[static_cast<size_t>(z) * width + x]);
        }
    }
    s_sum[threadIdx.x] = local_sum;
    __syncthreads();

    for (uint32_t stride = blockDim.x >> 1; stride > 0; stride >>= 1) {
        if (threadIdx.x < stride) {
            s_sum[threadIdx.x] += s_sum[threadIdx.x + stride];
        }
        __syncthreads();
    }

    const float dc_mean = enable_dc_sub ? (s_sum[0] / static_cast<float>(depth)) : 0.0f;
    const size_t x_off = static_cast<size_t>(x) * depth;

    for (uint32_t z = threadIdx.x; z < depth; z += blockDim.x) {
        const float raw_val = static_cast<float>(raw_u16[static_cast<size_t>(z) * width + x]);
        ascan_float[x_off + z] = (raw_val - dc_mean) * window[z];
    }
    __syncthreads();

    for (uint32_t z = threadIdx.x; z < depth; z += blockDim.x) {
        float val = 0.0f;
        if (enable_kspace) {
            const uint32_t i0 = low_idx[z];
            const float w = frac_w[z];
            val = ascan_float[x_off + i0] * (1.0f - w) + ascan_float[x_off + i0 + 1U] * w;
        } else {
            val = ascan_float[x_off + z];
        }

        if (enable_dispersion) {
            const cufftComplex p = phasors[z];
            complex_out[x_off + z] = make_cuFloatComplex(val * p.x, val * p.y);
        } else {
            complex_out[x_off + z] = make_cuFloatComplex(val, 0.0f);
        }
    }
}

/**
 * @brief Scales inverse cuFFT output by 1/depth, maps 10*log10(|z|^2) clamped to [min_db, max_db],
 * and reduces min/max/noise-floor statistics matching EnvelopeDetector::detect_db.
 */
__global__ void k_oct_envelope_db_stats(
    const cufftComplex* __restrict__ complex_in,
    float* __restrict__ out_db,
    ReconstructionStatsGpu* __restrict__ stats,
    size_t total_elements,
    float inv_depth,
    float min_db,
    float max_db
) {
    __shared__ float s_min[256];
    __shared__ float s_max[256];
    __shared__ float s_noise_sum[256];
    __shared__ uint32_t s_noise_cnt[256];

    float l_min = 1e30f;
    float l_max = -1e30f;
    float l_noise_sum = 0.0f;
    uint32_t l_noise_cnt = 0;

    const size_t tid = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    const size_t grid_stride = static_cast<size_t>(gridDim.x) * blockDim.x;
    const float noise_thresh = min_db + 15.0f;

    for (size_t i = tid; i < total_elements; i += grid_stride) {
        const cufftComplex c = complex_in[i];
        const float re = c.x * inv_depth;
        const float im = c.y * inv_depth;
        const float mag_sq = re * re + im * im;
        float db = (mag_sq > 1e-12f) ? (10.0f * log10f(mag_sq)) : 0.0f;
        db = fminf(fmaxf(db, min_db), max_db);
        out_db[i] = db;

        if (db < l_min) l_min = db;
        if (db > l_max) l_max = db;
        if (db < noise_thresh) {
            l_noise_sum += db;
            l_noise_cnt += 1U;
        }
    }

    s_min[threadIdx.x] = l_min;
    s_max[threadIdx.x] = l_max;
    s_noise_sum[threadIdx.x] = l_noise_sum;
    s_noise_cnt[threadIdx.x] = l_noise_cnt;
    __syncthreads();

    for (uint32_t stride = blockDim.x >> 1; stride > 0; stride >>= 1) {
        if (threadIdx.x < stride) {
            s_min[threadIdx.x] = fminf(s_min[threadIdx.x], s_min[threadIdx.x + stride]);
            s_max[threadIdx.x] = fmaxf(s_max[threadIdx.x], s_max[threadIdx.x + stride]);
            s_noise_sum[threadIdx.x] += s_noise_sum[threadIdx.x + stride];
            s_noise_cnt[threadIdx.x] += s_noise_cnt[threadIdx.x + stride];
        }
        __syncthreads();
    }

    if (threadIdx.x == 0) {
        atomic_min_float(&stats->min_db, s_min[0]);
        atomic_max_float(&stats->max_db, s_max[0]);
        if (s_noise_cnt[0] > 0U) {
            atomicAdd(&stats->noise_sum, s_noise_sum[0]);
            atomicAdd(&stats->noise_count, s_noise_cnt[0]);
        }
    }
}

} // namespace

struct CUDAReconstructionEngine::Impl {
    ReconstructionParams params{};
    bool configured{false};

    cudaStream_t stream{nullptr};
    cufftHandle plan{0};
    bool has_plan{false};

    uint16_t* h_raw_pinned{nullptr};
    float* h_out_db_pinned{nullptr};
    ReconstructionStatsGpu* h_stats_pinned{nullptr};

    uint16_t* d_raw_u16{nullptr};
    float* d_ascan_float{nullptr};
    cufftComplex* d_complex{nullptr};
    float* d_out_db{nullptr};
    float* d_window{nullptr};
    uint32_t* d_low_idx{nullptr};
    float* d_frac_w{nullptr};
    cufftComplex* d_phasors{nullptr};
    ReconstructionStatsGpu* d_stats{nullptr};

    uint64_t frames_processed{0};
    double total_latency_ms{0.0};
    double last_bscan_duration_ms{0.0};
    std::chrono::steady_clock::time_point start_time{std::chrono::steady_clock::now()};

    ~Impl() { release(); }

    void release() noexcept {
        if (stream) {
            (void)cudaStreamSynchronize(stream);
        }
        if (has_plan) {
            cufftDestroy(plan);
            has_plan = false;
        }
        if (d_raw_u16) { (void)cudaFree(d_raw_u16); d_raw_u16 = nullptr; }
        if (d_ascan_float) { (void)cudaFree(d_ascan_float); d_ascan_float = nullptr; }
        if (d_complex) { (void)cudaFree(d_complex); d_complex = nullptr; }
        if (d_out_db) { (void)cudaFree(d_out_db); d_out_db = nullptr; }
        if (d_window) { (void)cudaFree(d_window); d_window = nullptr; }
        if (d_low_idx) { (void)cudaFree(d_low_idx); d_low_idx = nullptr; }
        if (d_frac_w) { (void)cudaFree(d_frac_w); d_frac_w = nullptr; }
        if (d_phasors) { (void)cudaFree(d_phasors); d_phasors = nullptr; }
        if (d_stats) { (void)cudaFree(d_stats); d_stats = nullptr; }
        if (h_raw_pinned) { (void)cudaFreeHost(h_raw_pinned); h_raw_pinned = nullptr; }
        if (h_out_db_pinned) { (void)cudaFreeHost(h_out_db_pinned); h_out_db_pinned = nullptr; }
        if (h_stats_pinned) { (void)cudaFreeHost(h_stats_pinned); h_stats_pinned = nullptr; }
        if (stream) {
            (void)cudaStreamDestroy(stream);
            stream = nullptr;
        }
        configured = false;
    }
};

CUDAReconstructionEngine::CUDAReconstructionEngine()
    : impl_(std::make_unique<Impl>()) {
    ReconstructionParams defaults{};
    (void)configure(defaults);
}

CUDAReconstructionEngine::CUDAReconstructionEngine(const ReconstructionParams& params)
    : impl_(std::make_unique<Impl>()) {
    (void)configure(params);
}

CUDAReconstructionEngine::~CUDAReconstructionEngine() = default;
CUDAReconstructionEngine::CUDAReconstructionEngine(CUDAReconstructionEngine&&) noexcept = default;
CUDAReconstructionEngine& CUDAReconstructionEngine::operator=(CUDAReconstructionEngine&&) noexcept = default;

bool CUDAReconstructionEngine::is_cuda_device_available() noexcept {
    int count = 0;
    const cudaError_t err = cudaGetDeviceCount(&count);
    return (err == cudaSuccess && count > 0);
}

bool CUDAReconstructionEngine::configure(const ReconstructionParams& params) {
    if (!impl_) {
        impl_ = std::make_unique<Impl>();
    }
    impl_->release();

    const size_t width = params.raw_width;
    const size_t depth = params.raw_depth;
    if (width == 0 || depth == 0 || (depth & (depth - 1U)) != 0U) {
        return false;
    }
    if (!is_cuda_device_available()) {
        return false;
    }

    if (cudaStreamCreateWithFlags(&impl_->stream, cudaStreamNonBlocking) != cudaSuccess) {
        impl_->release();
        return false;
    }

    const size_t total = width * depth;
    if (cudaMallocHost(reinterpret_cast<void**>(&impl_->h_raw_pinned), total * sizeof(uint16_t)) != cudaSuccess ||
        cudaMallocHost(reinterpret_cast<void**>(&impl_->h_out_db_pinned), total * sizeof(float)) != cudaSuccess ||
        cudaMallocHost(reinterpret_cast<void**>(&impl_->h_stats_pinned), sizeof(ReconstructionStatsGpu)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_raw_u16), total * sizeof(uint16_t)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_ascan_float), total * sizeof(float)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_complex), total * sizeof(cufftComplex)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_out_db), total * sizeof(float)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_window), depth * sizeof(float)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_low_idx), depth * sizeof(uint32_t)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_frac_w), depth * sizeof(float)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_phasors), depth * sizeof(cufftComplex)) != cudaSuccess ||
        cudaMalloc(reinterpret_cast<void**>(&impl_->d_stats), sizeof(ReconstructionStatsGpu)) != cudaSuccess) {
        impl_->release();
        return false;
    }

    // Build window, k-space resampling, and dispersion LUTs identical to CPUReconstructionEngine.
    std::vector<float> h_window(depth, 1.0f);
    for (size_t i = 0; i < depth; ++i) {
        float w = 1.0f;
        switch (params.window) {
            case WindowFunction::HANNING:
                w = 0.5f * (1.0f - std::cos(2.0f * kPiF * static_cast<float>(i) / static_cast<float>(depth - 1)));
                break;
            case WindowFunction::HAMMING:
                w = 0.54f - 0.46f * std::cos(2.0f * kPiF * static_cast<float>(i) / static_cast<float>(depth - 1));
                break;
            case WindowFunction::GAUSSIAN: {
                const float x = (static_cast<float>(i) - static_cast<float>(depth - 1) * 0.5f) /
                                (params.gaussian_sigma * static_cast<float>(depth - 1) * 0.5f);
                w = std::exp(-0.5f * x * x);
                break;
            }
            case WindowFunction::RECTANGULAR:
            default:
                w = 1.0f;
                break;
        }
        h_window[i] = w;
    }

    KSpaceResampler resampler(depth, params.center_wavelength_nm, params.bandwidth_nm);
    const float k_min = resampler.k_min();
    const float k_max = resampler.k_max();
    const float l_min_um = (params.center_wavelength_nm - params.bandwidth_nm * 0.5f) * 1e-3f;
    const float l_max_um = (params.center_wavelength_nm + params.bandwidth_nm * 0.5f) * 1e-3f;
    std::vector<float> raw_k(depth);
    const float dl = (l_max_um - l_min_um) / static_cast<float>(depth - 1);
    for (size_t i = 0; i < depth; ++i) {
        raw_k[i] = (2.0f * kPiF) / (l_min_um + static_cast<float>(i) * dl);
    }
    const float dk_uniform = (k_max - k_min) / static_cast<float>(depth - 1);
    std::vector<uint32_t> h_low_idx(depth, 0);
    std::vector<float> h_frac_w(depth, 0.0f);
    for (size_t j = 0; j < depth; ++j) {
        const float target_k = k_min + static_cast<float>(j) * dk_uniform;
        size_t idx = 0;
        for (size_t i = 0; i < depth - 1; ++i) {
            if (target_k >= raw_k[i + 1] && target_k <= raw_k[i]) {
                idx = i;
                break;
            }
        }
        if (target_k < raw_k[depth - 1]) {
            idx = depth - 2;
        }
        h_low_idx[j] = static_cast<uint32_t>(idx);
        const float span = raw_k[idx] - raw_k[idx + 1];
        h_frac_w[j] = (std::abs(span) > 1e-9f) ? ((raw_k[idx] - target_k) / span) : 0.0f;
    }

    const float k0 = (k_min + k_max) * 0.5f;
    const float dk = (k_max - k_min) / static_cast<float>(depth - 1);
    std::vector<cufftComplex> h_phasors(depth);
    for (size_t j = 0; j < depth; ++j) {
        const float delta_k = (k_min + static_cast<float>(j) * dk) - k0;
        const float phi = params.dispersion_a2 * (delta_k * delta_k) +
                          params.dispersion_a3 * (delta_k * delta_k * delta_k);
        h_phasors[j] = make_cuFloatComplex(std::cos(phi), -std::sin(phi));
    }

    if (cudaMemcpyAsync(impl_->d_window, h_window.data(), depth * sizeof(float), cudaMemcpyHostToDevice, impl_->stream) != cudaSuccess ||
        cudaMemcpyAsync(impl_->d_low_idx, h_low_idx.data(), depth * sizeof(uint32_t), cudaMemcpyHostToDevice, impl_->stream) != cudaSuccess ||
        cudaMemcpyAsync(impl_->d_frac_w, h_frac_w.data(), depth * sizeof(float), cudaMemcpyHostToDevice, impl_->stream) != cudaSuccess ||
        cudaMemcpyAsync(impl_->d_phasors, h_phasors.data(), depth * sizeof(cufftComplex), cudaMemcpyHostToDevice, impl_->stream) != cudaSuccess) {
        impl_->release();
        return false;
    }

    if (cufftPlan1d(&impl_->plan, static_cast<int>(depth), CUFFT_C2C, static_cast<int>(width)) != CUFFT_SUCCESS) {
        impl_->release();
        return false;
    }
    impl_->has_plan = true;
    if (cufftSetStream(impl_->plan, impl_->stream) != CUFFT_SUCCESS) {
        impl_->release();
        return false;
    }
    if (cudaStreamSynchronize(impl_->stream) != cudaSuccess) {
        impl_->release();
        return false;
    }

    impl_->params = params;
    impl_->configured = true;
    impl_->frames_processed = 0;
    impl_->total_latency_ms = 0.0;
    impl_->last_bscan_duration_ms = 0.0;
    impl_->start_time = std::chrono::steady_clock::now();
    return true;
}

bool CUDAReconstructionEngine::process_b_scan(
    const HAL::RawFrameView& raw_frame,
    ReconstructedBScanView& out_b_scan
) {
    if (!impl_ || !impl_->configured || !raw_frame.data) {
        return false;
    }

    const auto t_start = std::chrono::high_resolution_clock::now();
    const uint32_t width = impl_->params.raw_width;
    const uint32_t depth = impl_->params.raw_depth;
    const size_t total = static_cast<size_t>(width) * depth;

    std::copy_n(raw_frame.data, total, impl_->h_raw_pinned);

    ReconstructionStatsGpu init_stats{
        std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max(),
        0.0f,
        0U
    };
    *impl_->h_stats_pinned = init_stats;

    if (cudaMemcpyAsync(impl_->d_raw_u16, impl_->h_raw_pinned, total * sizeof(uint16_t), cudaMemcpyHostToDevice, impl_->stream) != cudaSuccess ||
        cudaMemcpyAsync(impl_->d_stats, impl_->h_stats_pinned, sizeof(ReconstructionStatsGpu), cudaMemcpyHostToDevice, impl_->stream) != cudaSuccess) {
        return false;
    }

    k_oct_preprocess_kspace_dispersion<<<width, 256, 0, impl_->stream>>>(
        impl_->d_raw_u16,
        impl_->d_ascan_float,
        impl_->d_complex,
        impl_->d_window,
        impl_->d_low_idx,
        impl_->d_frac_w,
        impl_->d_phasors,
        width,
        depth,
        impl_->params.enable_dc_subtraction,
        impl_->params.enable_kspace_resampling,
        impl_->params.enable_dispersion_compensation
    );

    if (cufftExecC2C(impl_->plan, impl_->d_complex, impl_->d_complex, CUFFT_INVERSE) != CUFFT_SUCCESS) {
        return false;
    }

    constexpr uint32_t kEnvThreads = 256;
    const uint32_t env_blocks = static_cast<uint32_t>(
        std::min<size_t>((total + kEnvThreads - 1U) / kEnvThreads, 1024U)
    );
    k_oct_envelope_db_stats<<<env_blocks, kEnvThreads, 0, impl_->stream>>>(
        impl_->d_complex,
        impl_->d_out_db,
        impl_->d_stats,
        total,
        1.0f / static_cast<float>(depth),
        impl_->params.min_db,
        impl_->params.max_db
    );

    if (cudaMemcpyAsync(impl_->h_out_db_pinned, impl_->d_out_db, total * sizeof(float), cudaMemcpyDeviceToHost, impl_->stream) != cudaSuccess ||
        cudaMemcpyAsync(impl_->h_stats_pinned, impl_->d_stats, sizeof(ReconstructionStatsGpu), cudaMemcpyDeviceToHost, impl_->stream) != cudaSuccess ||
        cudaStreamSynchronize(impl_->stream) != cudaSuccess) {
        return false;
    }

    const auto t_end = std::chrono::high_resolution_clock::now();
    impl_->last_bscan_duration_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
    impl_->total_latency_ms += impl_->last_bscan_duration_ms;
    impl_->frames_processed++;

    const float min_val = impl_->h_stats_pinned->min_db;
    const float max_val = impl_->h_stats_pinned->max_db;
    const float noise_floor = (impl_->h_stats_pinned->noise_count > 0U)
        ? (impl_->h_stats_pinned->noise_sum / static_cast<float>(impl_->h_stats_pinned->noise_count))
        : impl_->params.min_db;

    out_b_scan.frame_index = raw_frame.frame_index;
    out_b_scan.timestamp_ns = raw_frame.timestamp_ns;
    out_b_scan.width = width;
    out_b_scan.depth = depth;
    out_b_scan.db_reflectivity = impl_->h_out_db_pinned;
    out_b_scan.total_voxels = total;
    out_b_scan.min_val_db = min_val;
    out_b_scan.max_val_db = max_val;
    out_b_scan.peak_snr_db = std::max(0.0f, max_val - noise_floor);
    return true;
}

void CUDAReconstructionEngine::reset() {
    if (!impl_) {
        return;
    }
    impl_->frames_processed = 0;
    impl_->total_latency_ms = 0.0;
    impl_->last_bscan_duration_ms = 0.0;
    impl_->start_time = std::chrono::steady_clock::now();
}

ReconstructionTelemetry CUDAReconstructionEngine::get_telemetry() const {
    ReconstructionTelemetry t{};
    if (!impl_) {
        return t;
    }
    t.frames_processed = impl_->frames_processed;
    t.last_bscan_duration_ms = impl_->last_bscan_duration_ms;
    t.average_latency_ms = (impl_->frames_processed > 0)
        ? (impl_->total_latency_ms / static_cast<double>(impl_->frames_processed))
        : 0.0;
    const auto now = std::chrono::steady_clock::now();
    const double elapsed_sec = std::chrono::duration<double>(now - impl_->start_time).count();
    t.throughput_fps = (elapsed_sec > 0.001) ? (static_cast<double>(impl_->frames_processed) / elapsed_sec) : 0.0;
    return t;
}

} // namespace SurgicalCore::Reconstruction
