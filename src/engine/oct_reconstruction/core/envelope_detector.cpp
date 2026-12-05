#include "envelope_detector.hpp"
#include <cmath>
#include <algorithm>
#include <limits>

namespace SurgicalCore::Reconstruction {

EnvelopeDetector::EnvelopeDetector(float min_db, float max_db)
    : min_db_(min_db), max_db_(max_db) {}

void EnvelopeDetector::detect_db(
    const std::complex<float>* complex_signal,
    float* out_db,
    size_t count,
    float& out_min,
    float& out_max,
    float& out_peak_snr
) const {
    if (count == 0 || !complex_signal || !out_db) return;

    float min_val = std::numeric_limits<float>::max();
    float max_val = -std::numeric_limits<float>::max();
    double sum_noise = 0.0;
    size_t noise_count = 0;

    for (size_t i = 0; i < count; ++i) {
        const float real = complex_signal[i].real();
        const float imag = complex_signal[i].imag();
        const float mag_sq = real * real + imag * imag;

        // 10 * log10(mag_sq) = 20 * log10(magnitude)
        float db = (mag_sq > 1e-12f) ? 10.0f * std::log10(mag_sq) : 0.0f;
        // Normalize and clamp to calibrated dynamic range
        db = std::clamp(db, min_db_, max_db_);
        out_db[i] = db;

        if (db < min_val) min_val = db;
        if (db > max_val) max_val = db;

        // Accumulate lower 20% values as approximate noise floor
        if (db < min_db_ + 15.0f) {
            sum_noise += db;
            noise_count++;
        }
    }

    out_min = min_val;
    out_max = max_val;
    const float noise_floor = (noise_count > 0) ? static_cast<float>(sum_noise / noise_count) : min_db_;
    out_peak_snr = std::max(0.0f, max_val - noise_floor);
}

} // namespace SurgicalCore::Reconstruction
