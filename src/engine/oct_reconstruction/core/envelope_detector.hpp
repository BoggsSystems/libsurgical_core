#pragma once

#include <complex>
#include <vector>
#include <cstddef>

namespace SurgicalCore::Reconstruction {

class EnvelopeDetector {
public:
    EnvelopeDetector(float min_db = 0.0f, float max_db = 95.0f);

    void detect_db(
        const std::complex<float>* complex_signal,
        float* out_db,
        size_t count,
        float& out_min,
        float& out_max,
        float& out_peak_snr
    ) const;

    void set_dynamic_range(float min_db, float max_db) noexcept {
        min_db_ = min_db;
        max_db_ = max_db;
    }

private:
    float min_db_{0.0f};
    float max_db_{95.0f};
};

} // namespace SurgicalCore::Reconstruction
