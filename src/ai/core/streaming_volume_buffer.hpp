#pragma once

#include <vector>
#include <mutex>
#include <condition_variable>
#include <cstdint>
#include <cstddef>
#include <atomic>
#include <chrono>

namespace SurgicalCore::AI {

struct StreamingBufferTelemetry {
    uint64_t total_slices_received{0};
    uint64_t total_slices_dropped{0};
    uint32_t current_buffer_occupancy{0};
    uint32_t peak_buffer_occupancy{0};
    double mean_interframe_interval_us{0.0};
};

class StreamingVolumeBuffer {
public:
    StreamingVolumeBuffer(uint32_t width, uint32_t depth, uint32_t capacity_y);
    ~StreamingVolumeBuffer() = default;

    // Non-copyable, non-movable
    StreamingVolumeBuffer(const StreamingVolumeBuffer&) = delete;
    StreamingVolumeBuffer& operator=(const StreamingVolumeBuffer&) = delete;

    // Ingest a new 2D B-scan slice
    bool push_b_scan(uint32_t y_index, const float* slice_data, size_t count, uint64_t timestamp_ns = 0);

    // Extract an accumulated 3D slab for sliding-window inference
    // Dimensions of extracted slab: width_ * num_slices * depth_
    bool extract_slab(uint32_t start_y, uint32_t num_slices, float* out_buffer, size_t max_floats);

    // Wait until at least num_slices are available starting from start_y, or timeout
    bool wait_for_slab(uint32_t start_y, uint32_t num_slices, std::chrono::milliseconds timeout);

    // Reset buffer state
    void reset();

    // Signal any waiting consumer to unblock (e.g. on shutdown)
    void notify_shutdown();

    [[nodiscard]] uint32_t width() const noexcept { return width_; }
    [[nodiscard]] uint32_t depth() const noexcept { return depth_; }
    [[nodiscard]] uint32_t capacity_y() const noexcept { return capacity_y_; }
    [[nodiscard]] uint32_t highest_y() const noexcept { return highest_y_.load(); }
    [[nodiscard]] bool is_shutdown() const noexcept { return shutdown_.load(); }
    [[nodiscard]] StreamingBufferTelemetry get_telemetry() const;

private:
    uint32_t width_{0};
    uint32_t depth_{0};
    uint32_t capacity_y_{0};
    size_t slice_elements_{0};

    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::atomic<bool> shutdown_{false};

    // Pre-allocated flat buffer: capacity_y_ * slice_elements_
    std::vector<float> buffer_data_;
    // Availability mask: bit/flag indicating which Y indices have been populated
    std::vector<bool> slice_valid_;
    std::vector<uint64_t> slice_timestamps_;

    std::atomic<uint32_t> highest_y_{0};
    std::atomic<uint32_t> active_slice_count_{0};

    // Telemetry
    uint64_t total_slices_received_{0};
    uint64_t total_slices_dropped_{0};
    uint32_t peak_occupancy_{0};
    uint64_t last_frame_timestamp_ns_{0};
    double sum_interframe_intervals_us_{0.0};
    uint64_t interval_count_{0};
};

} // namespace SurgicalCore::AI
