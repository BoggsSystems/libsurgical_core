#pragma once

#include <cstdint>
#include <cstddef>
#include <string>

namespace SurgicalCore::HAL {

struct FrameGrabberConfig {
    uint32_t channel_count{4};            // CoaXPress 2.0 4-channel (CXP-12)
    uint32_t line_count{2048};            // e.g. 2048 A-scans
    uint32_t pixels_per_line{2048};       // e.g. 2048 spectral bins
    uint8_t bit_depth{16};                // 16-bit ADC
    float line_rate_khz{250.0f};          // 250 kHz line frequency
    size_t ring_buffer_depth{64};         // Number of pre-allocated frame slots
};

struct RawFrameView {
    uint64_t frame_index{0};
    uint64_t timestamp_ns{0};
    uint32_t width{0};
    uint32_t height{0};
    uint8_t bit_depth{16};
    uint8_t phase_step_index{0};          // 0, 1, 2, 3 for 4-step harmonic phase modulation
    const uint16_t* data{nullptr};        // Zero-copy pointer to pinned DMA memory
    size_t data_size_bytes{0};
};

struct FrameGrabberTelemetry {
    uint64_t frames_acquired{0};
    uint64_t frames_dropped{0};
    double sustained_gbps{0.0};
    float sensor_temp_c{37.0f};
    bool is_locked{true};
    bool pcie_dma_active{false};
};

class IFrameGrabber {
public:
    virtual ~IFrameGrabber() = default;

    virtual bool configure(const FrameGrabberConfig& config) = 0;
    virtual bool start_acquisition() = 0;
    virtual void stop_acquisition() = 0;
    virtual bool is_acquiring() const = 0;

    // Zero-copy frame acquisition with timeout
    virtual bool acquire_frame(RawFrameView& frame, uint32_t timeout_ms = 100) = 0;
    virtual void release_frame(uint64_t frame_index) = 0;

    virtual FrameGrabberTelemetry get_telemetry() const = 0;
};

} // namespace SurgicalCore::HAL
