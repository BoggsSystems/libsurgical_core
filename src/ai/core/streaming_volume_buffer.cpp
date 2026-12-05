#include "streaming_volume_buffer.hpp"
#include <cstring>
#include <algorithm>

namespace SurgicalCore::AI {

StreamingVolumeBuffer::StreamingVolumeBuffer(uint32_t width, uint32_t depth, uint32_t capacity_y)
    : width_(width), depth_(depth), capacity_y_(capacity_y),
      slice_elements_(static_cast<size_t>(width) * depth) {
    if (width_ > 0 && depth_ > 0 && capacity_y_ > 0) {
        buffer_data_.assign(static_cast<size_t>(capacity_y_) * slice_elements_, 0.0f);
        slice_valid_.assign(capacity_y_, false);
        slice_timestamps_.assign(capacity_y_, 0);
    }
}

bool StreamingVolumeBuffer::push_b_scan(uint32_t y_index, const float* slice_data, size_t count, uint64_t timestamp_ns) {
    if (!slice_data || count != slice_elements_ || capacity_y_ == 0) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (shutdown_.load()) {
            return false;
        }

        uint32_t slot = y_index % capacity_y_;
        if (slice_valid_[slot]) {
            // Overwriting unextracted slice: record drop
            total_slices_dropped_++;
        } else {
            active_slice_count_++;
        }

        float* dest = buffer_data_.data() + (static_cast<size_t>(slot) * slice_elements_);
        std::memcpy(dest, slice_data, count * sizeof(float));

        slice_valid_[slot] = true;
        slice_timestamps_[slot] = timestamp_ns;

        total_slices_received_++;
        if (y_index > highest_y_.load()) {
            highest_y_.store(y_index);
        }

        uint32_t current_occ = active_slice_count_.load();
        if (current_occ > peak_occupancy_) {
            peak_occupancy_ = current_occ;
        }

        // Telemetry interval
        if (last_frame_timestamp_ns_ > 0 && timestamp_ns > last_frame_timestamp_ns_) {
            double interval_us = static_cast<double>(timestamp_ns - last_frame_timestamp_ns_) / 1000.0;
            sum_interframe_intervals_us_ += interval_us;
            interval_count_++;
        }
        last_frame_timestamp_ns_ = timestamp_ns;
    }

    cv_.notify_all();
    return true;
}

bool StreamingVolumeBuffer::extract_slab(uint32_t start_y, uint32_t num_slices, float* out_buffer, size_t max_floats) {
    if (!out_buffer || num_slices == 0 || capacity_y_ == 0) {
        return false;
    }

    size_t total_needed = static_cast<size_t>(num_slices) * slice_elements_;
    if (max_floats < total_needed) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    for (uint32_t i = 0; i < num_slices; ++i) {
        uint32_t y = start_y + i;
        uint32_t slot = y % capacity_y_;

        float* dst = out_buffer + (static_cast<size_t>(i) * slice_elements_);
        if (slice_valid_[slot]) {
            const float* src = buffer_data_.data() + (static_cast<size_t>(slot) * slice_elements_);
            std::memcpy(dst, src, slice_elements_ * sizeof(float));
            // Mark extracted if desired or keep active
        } else {
            // Zero-fill missing slice
            std::memset(dst, 0, slice_elements_ * sizeof(float));
        }
    }

    return true;
}

bool StreamingVolumeBuffer::wait_for_slab(uint32_t start_y, uint32_t num_slices, std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    uint32_t target_y = start_y + num_slices - 1;

    return cv_.wait_for(lock, timeout, [&]() {
        if (shutdown_.load()) return true;
        return highest_y_.load() >= target_y;
    });
}

void StreamingVolumeBuffer::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::fill(buffer_data_.begin(), buffer_data_.end(), 0.0f);
    std::fill(slice_valid_.begin(), slice_valid_.end(), false);
    std::fill(slice_timestamps_.begin(), slice_timestamps_.end(), 0);
    highest_y_.store(0);
    active_slice_count_.store(0);
    total_slices_received_ = 0;
    total_slices_dropped_ = 0;
    peak_occupancy_ = 0;
    last_frame_timestamp_ns_ = 0;
    sum_interframe_intervals_us_ = 0.0;
    interval_count_ = 0;
    shutdown_.store(false);
}

void StreamingVolumeBuffer::notify_shutdown() {
    shutdown_.store(true);
    cv_.notify_all();
}

StreamingBufferTelemetry StreamingVolumeBuffer::get_telemetry() const {
    std::lock_guard<std::mutex> lock(mutex_);
    StreamingBufferTelemetry t{};
    t.total_slices_received = total_slices_received_;
    t.total_slices_dropped = total_slices_dropped_;
    t.current_buffer_occupancy = active_slice_count_.load();
    t.peak_buffer_occupancy = peak_occupancy_;
    if (interval_count_ > 0) {
        t.mean_interframe_interval_us = sum_interframe_intervals_us_ / static_cast<double>(interval_count_);
    }
    return t;
}

} // namespace SurgicalCore::AI
