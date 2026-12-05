#include "fast_fourier_transform.hpp"
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

#if defined(SURGICAL_CORE_HAS_ACCELERATE) || defined(__APPLE__)
#include <Accelerate/Accelerate.h>
#define SURGICAL_CORE_USE_ACCELERATE 1
#elif defined(SURGICAL_CORE_HAS_FFTW)
#include <fftw3.h>
#define SURGICAL_CORE_USE_FFTW 1
#endif

namespace SurgicalCore::Reconstruction {

struct FastFourierTransform::Impl {
#if defined(SURGICAL_CORE_USE_ACCELERATE)
    FFTSetup setup_{nullptr};
    vDSP_Length log2n_{0};

    explicit Impl(size_t /*n*/, uint32_t levels) : log2n_(levels) {
        setup_ = vDSP_create_fftsetup(log2n_, FFT_RADIX2);
    }

    ~Impl() {
        if (setup_) {
            vDSP_destroy_fftsetup(setup_);
            setup_ = nullptr;
        }
    }

    void transform(std::complex<float>* data, size_t n, bool inverse) const {
        std::vector<float> real(n);
        std::vector<float> imag(n);
        DSPSplitComplex split{real.data(), imag.data()};

        vDSP_ctoz(reinterpret_cast<const DSPComplex*>(data), 2, &split, 1, n);
        vDSP_fft_zip(setup_, &split, 1, log2n_, inverse ? FFT_INVERSE : FFT_FORWARD);

        if (inverse) {
            float scale = 1.0f / static_cast<float>(n);
            vDSP_vsmul(split.realp, 1, &scale, split.realp, 1, n);
            vDSP_vsmul(split.imagp, 1, &scale, split.imagp, 1, n);
        }

        vDSP_ztoc(&split, 1, reinterpret_cast<DSPComplex*>(data), 2, n);
    }

    void transform_batch(std::complex<float>* data, size_t n, size_t batch_size, bool inverse) const {
        const float scale = 1.0f / static_cast<float>(n);
        #pragma omp parallel
        {
            std::vector<float> local_real(n);
            std::vector<float> local_imag(n);
            DSPSplitComplex split{local_real.data(), local_imag.data()};

            #pragma omp for schedule(static)
            for (size_t b = 0; b < batch_size; ++b) {
                std::complex<float>* ptr = data + b * n;
                vDSP_ctoz(reinterpret_cast<const DSPComplex*>(ptr), 2, &split, 1, n);
                vDSP_fft_zip(setup_, &split, 1, log2n_, inverse ? FFT_INVERSE : FFT_FORWARD);

                if (inverse) {
                    vDSP_vsmul(split.realp, 1, &scale, split.realp, 1, n);
                    vDSP_vsmul(split.imagp, 1, &scale, split.imagp, 1, n);
                }

                vDSP_ztoc(&split, 1, reinterpret_cast<DSPComplex*>(ptr), 2, n);
            }
        }
    }

#elif defined(SURGICAL_CORE_USE_FFTW)
    fftwf_plan forward_plan_{nullptr};
    fftwf_plan inverse_plan_{nullptr};
    mutable std::vector<std::complex<float>> in_buf_;
    mutable std::vector<std::complex<float>> out_buf_;

    explicit Impl(size_t n, uint32_t /*levels*/) {
        in_buf_.resize(n);
        out_buf_.resize(n);
        forward_plan_ = fftwf_plan_dft_1d(
            static_cast<int>(n),
            reinterpret_cast<fftwf_complex*>(in_buf_.data()),
            reinterpret_cast<fftwf_complex*>(out_buf_.data()),
            FFTW_FORWARD, FFTW_ESTIMATE
        );
        inverse_plan_ = fftwf_plan_dft_1d(
            static_cast<int>(n),
            reinterpret_cast<fftwf_complex*>(in_buf_.data()),
            reinterpret_cast<fftwf_complex*>(out_buf_.data()),
            FFTW_BACKWARD, FFTW_ESTIMATE
        );
    }

    ~Impl() {
        if (forward_plan_) fftwf_destroy_plan(forward_plan_);
        if (inverse_plan_) fftwf_destroy_plan(inverse_plan_);
    }

    void transform(std::complex<float>* data, size_t n, bool inverse) const {
        fftwf_plan plan = inverse ? inverse_plan_ : forward_plan_;
        fftwf_execute_dft(
            plan,
            reinterpret_cast<fftwf_complex*>(data),
            reinterpret_cast<fftwf_complex*>(data)
        );
        if (inverse) {
            const float norm = 1.0f / static_cast<float>(n);
            for (size_t i = 0; i < n; ++i) {
                data[i] *= norm;
            }
        }
    }

    void transform_batch(std::complex<float>* data, size_t n, size_t batch_size, bool inverse) const {
        #pragma omp parallel for schedule(static)
        for (size_t b = 0; b < batch_size; ++b) {
            transform(data + b * n, n, inverse);
        }
    }

#else
    explicit Impl(size_t /*n*/, uint32_t /*levels*/) {}
    ~Impl() = default;

    void transform(std::complex<float>* /*data*/, size_t /*n*/, bool /*inverse*/) const {}
    void transform_batch(std::complex<float>* /*data*/, size_t /*n*/, size_t /*batch_size*/, bool /*inverse*/) const {}
#endif
};

FastFourierTransform::FastFourierTransform(size_t n) : n_(n) {
    if (n == 0 || (n & (n - 1)) != 0) {
        throw std::invalid_argument("FFT size must be a power of two");
    }

    levels_ = 0;
    while ((1ULL << levels_) < n_) {
        levels_++;
    }

    // Precompute bit-reversal permutation indices for fallback
    bit_reversed_indices_.resize(n_);
    for (size_t i = 0; i < n_; ++i) {
        size_t rev = 0;
        for (uint32_t j = 0; j < levels_; ++j) {
            if ((i >> j) & 1) {
                rev |= (1ULL << (levels_ - 1 - j));
            }
        }
        bit_reversed_indices_[i] = rev;
    }

    // Precompute twiddle factors for fallback: W_N^k = exp(-2*pi*i*k / N)
    twiddle_factors_.resize(n_ / 2);
    for (size_t i = 0; i < n_ / 2; ++i) {
        const float angle = -2.0f * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(n_);
        twiddle_factors_[i] = std::complex<float>(std::cos(angle), std::sin(angle));
    }

    impl_ = std::make_unique<Impl>(n_, levels_);
}

FastFourierTransform::~FastFourierTransform() = default;
FastFourierTransform::FastFourierTransform(FastFourierTransform&&) noexcept = default;
FastFourierTransform& FastFourierTransform::operator=(FastFourierTransform&&) noexcept = default;

void FastFourierTransform::transform(std::complex<float>* data, bool inverse) const {
#if defined(SURGICAL_CORE_USE_ACCELERATE) || defined(SURGICAL_CORE_USE_FFTW)
    if (impl_) {
        impl_->transform(data, n_, inverse);
        return;
    }
#endif

    // Fallback: Scalar Cooley-Tukey Radix-2
    // 1. Bit-reversal permutation
    for (size_t i = 0; i < n_; ++i) {
        const size_t rev = bit_reversed_indices_[i];
        if (i < rev) {
            std::swap(data[i], data[rev]);
        }
    }

    // 2. Cooley-Tukey Radix-2 butterfly passes
    for (size_t len = 2; len <= n_; len <<= 1) {
        const size_t half_len = len >> 1;
        const size_t step = n_ / len;

        for (size_t i = 0; i < n_; i += len) {
            for (size_t j = 0; j < half_len; ++j) {
                std::complex<float> w = twiddle_factors_[j * step];
                if (inverse) {
                    w = std::conj(w);
                }

                const std::complex<float> u = data[i + j];
                const std::complex<float> v = data[i + j + half_len] * w;
                data[i + j] = u + v;
                data[i + j + half_len] = u - v;
            }
        }
    }

    // 3. Normalization for inverse transform
    if (inverse) {
        const float norm = 1.0f / static_cast<float>(n_);
        for (size_t i = 0; i < n_; ++i) {
            data[i] *= norm;
        }
    }
}

void FastFourierTransform::transform_batch(std::complex<float>* data, size_t batch_size, bool inverse) const {
#if defined(SURGICAL_CORE_USE_ACCELERATE) || defined(SURGICAL_CORE_USE_FFTW)
    if (impl_) {
        impl_->transform_batch(data, n_, batch_size, inverse);
        return;
    }
#endif

    #pragma omp parallel for schedule(static)
    for (size_t b = 0; b < batch_size; ++b) {
        transform(data + b * n_, inverse);
    }
}

} // namespace SurgicalCore::Reconstruction
