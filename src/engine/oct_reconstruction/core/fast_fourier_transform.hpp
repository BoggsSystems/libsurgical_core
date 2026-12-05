#pragma once

#include <vector>
#include <complex>
#include <cstdint>
#include <cstddef>
#include <memory>

namespace SurgicalCore::Reconstruction {

class FastFourierTransform {
public:
    explicit FastFourierTransform(size_t n);
    ~FastFourierTransform();

    FastFourierTransform(const FastFourierTransform&) = delete;
    FastFourierTransform& operator=(const FastFourierTransform&) = delete;
    FastFourierTransform(FastFourierTransform&&) noexcept;
    FastFourierTransform& operator=(FastFourierTransform&&) noexcept;

    [[nodiscard]] size_t size() const noexcept { return n_; }

    // In-place 1D FFT (forward or inverse)
    void transform(std::complex<float>* data, bool inverse = false) const;

    // Batch 1D transform on multiple A-scans
    void transform_batch(std::complex<float>* data, size_t batch_size, bool inverse = false) const;

private:
    size_t n_{0};
    uint32_t levels_{0};
    std::vector<size_t> bit_reversed_indices_;
    std::vector<std::complex<float>> twiddle_factors_;

    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace SurgicalCore::Reconstruction
