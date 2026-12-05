#pragma once

#include "reconstruction_params.hpp"
#include "framegrabber_interface.hpp"
#include <cstdint>
#include <cstddef>

namespace SurgicalCore::Reconstruction {

struct ReconstructedBScanView {
    uint64_t frame_index{0};
    uint64_t timestamp_ns{0};
    uint32_t width{0};                    // Lateral resolution (A-scans)
    uint32_t depth{0};                    // Axial depth pixels (z)
    const float* db_reflectivity{nullptr};// Pointers to decibel reflectivity values (0 - 100 dB)
    size_t total_voxels{0};
    float peak_snr_db{0.0f};
    float min_val_db{0.0f};
    float max_val_db{0.0f};
};

struct ReconstructionTelemetry {
    uint64_t frames_processed{0};
    double average_latency_ms{0.0};
    double throughput_fps{0.0};
    double last_bscan_duration_ms{0.0};
};

class IOCTReconstructionEngine {
public:
    virtual ~IOCTReconstructionEngine() = default;

    virtual bool configure(const ReconstructionParams& params) = 0;
    virtual bool process_b_scan(const HAL::RawFrameView& raw_frame, ReconstructedBScanView& out_b_scan) = 0;
    virtual void reset() = 0;
    [[nodiscard]] virtual ReconstructionTelemetry get_telemetry() const = 0;
};

} // namespace SurgicalCore::Reconstruction
