#include "virtual_framegrabber.hpp"
#include <cstring>
#include <thread>
#include <chrono>

namespace SurgicalCore::HAL {

VirtualFrameGrabber::VirtualFrameGrabber(size_t ring_capacity) {
    (void)ring_capacity; // 64 is fixed template parameter for zero-overhead masking
}

VirtualFrameGrabber::~VirtualFrameGrabber() {
    stop_acquisition();
    stop_autonomous_streamer();
}

bool VirtualFrameGrabber::configure(const FrameGrabberConfig& config) {
    if (acquiring_.load(std::memory_order_relaxed)) {
        return false;
    }
    config_ = config;

    // Pre-allocate all slots inside the ring buffer to guarantee ZERO dynamic heap allocation in hot loop
    for (size_t i = 0; i < ring_buffer_.capacity(); ++i) {
        auto* slot = ring_buffer_.claim_write_slot();
        if (slot) {
            slot->width = config_.line_count;
            slot->height = config_.pixels_per_line;
            slot->bit_depth = config_.bit_depth;
            slot->pixels.resize(static_cast<size_t>(config_.line_count) * config_.pixels_per_line, 0);
            ring_buffer_.commit_write_slot();
        }
    }
    ring_buffer_.reset();

    configured_.store(true, std::memory_order_release);
    return true;
}

bool VirtualFrameGrabber::start_acquisition() {
    if (!configured_.load(std::memory_order_acquire)) {
        // Apply default configuration if not explicitly configured
        FrameGrabberConfig default_cfg;
        configure(default_cfg);
    }
    frames_acquired_.store(0, std::memory_order_relaxed);
    frames_dropped_.store(0, std::memory_order_relaxed);
    bytes_transferred_.store(0, std::memory_order_relaxed);
    start_time_ = std::chrono::steady_clock::now();

    acquiring_.store(true, std::memory_order_release);
    return true;
}

void VirtualFrameGrabber::stop_acquisition() {
    acquiring_.store(false, std::memory_order_release);
}

bool VirtualFrameGrabber::push_simulated_frame(
    uint64_t timestamp_ns,
    uint8_t phase_step,
    const uint16_t* pixels,
    size_t pixel_count
) {
    if (!acquiring_.load(std::memory_order_relaxed)) {
        return false;
    }

    auto* slot = ring_buffer_.claim_write_slot();
    if (!slot) {
        frames_dropped_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    const uint64_t current_idx = frames_acquired_.load(std::memory_order_relaxed);
    slot->frame_index = current_idx;
    slot->timestamp_ns = timestamp_ns;
    slot->phase_step_index = phase_step;

    if (slot->pixels.size() != pixel_count) {
        slot->pixels.resize(pixel_count);
    }

    if (pixels && pixel_count > 0) {
        std::memcpy(slot->pixels.data(), pixels, pixel_count * sizeof(uint16_t));
    }

    const size_t bytes = pixel_count * sizeof(uint16_t);
    bytes_transferred_.fetch_add(bytes, std::memory_order_relaxed);

    ring_buffer_.commit_write_slot();
    return true;
}

bool VirtualFrameGrabber::acquire_frame(RawFrameView& frame, uint32_t timeout_ms) {
    if (!acquiring_.load(std::memory_order_relaxed)) {
        return false;
    }

    const auto start_wait = std::chrono::steady_clock::now();
    const auto timeout_duration = std::chrono::milliseconds(timeout_ms);

    while (acquiring_.load(std::memory_order_relaxed)) {
        const auto* slot = ring_buffer_.peek();
        if (slot) {
            frame.frame_index = slot->frame_index;
            frame.timestamp_ns = slot->timestamp_ns;
            frame.width = slot->width;
            frame.height = slot->height;
            frame.bit_depth = slot->bit_depth;
            frame.phase_step_index = slot->phase_step_index;
            frame.data = slot->pixels.data();
            frame.data_size_bytes = slot->pixels.size() * sizeof(uint16_t);

            frames_acquired_.fetch_add(1, std::memory_order_relaxed);
            return true;
        }

        if (std::chrono::steady_clock::now() - start_wait >= timeout_duration) {
            break;
        }
        std::this_thread::yield();
    }

    return false;
}

void VirtualFrameGrabber::release_frame(uint64_t frame_index) {
    (void)frame_index;
    ring_buffer_.consume();
}

FrameGrabberTelemetry VirtualFrameGrabber::get_telemetry() const {
    FrameGrabberTelemetry t;
    t.frames_acquired = frames_acquired_.load(std::memory_order_relaxed);
    t.frames_dropped = frames_dropped_.load(std::memory_order_relaxed);
    t.is_locked = acquiring_.load(std::memory_order_relaxed);
    t.pcie_dma_active = t.is_locked;
    t.sensor_temp_c = 36.8f;

    const auto now = std::chrono::steady_clock::now();
    const double elapsed_sec = std::chrono::duration<double>(now - start_time_).count();
    if (elapsed_sec > 0.001) {
        const uint64_t total_bytes = bytes_transferred_.load(std::memory_order_relaxed);
        t.sustained_gbps = (total_bytes * 8.0) / (elapsed_sec * 1e9);
    } else {
        t.sustained_gbps = 0.0;
    }

    return t;
}

void VirtualFrameGrabber::start_autonomous_streamer(double target_fps) {
    if (streamer_running_.load(std::memory_order_relaxed)) return;

    streamer_running_.store(true, std::memory_order_release);
    streamer_thread_ = std::thread([this, target_fps]() {
        const auto frame_period = std::chrono::duration<double>(1.0 / target_fps);
        std::vector<uint16_t> synthetic_pixels(config_.line_count * config_.pixels_per_line, 2048);

        uint64_t frame_counter = 0;
        while (streamer_running_.load(std::memory_order_relaxed)) {
            const auto t_next = std::chrono::steady_clock::now() +
                                std::chrono::duration_cast<std::chrono::nanoseconds>(frame_period);

            const uint64_t now_ns = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch()
                ).count()
            );

            // Modulate a moving fringe band
            synthetic_pixels[0] = static_cast<uint16_t>(frame_counter & 0xFFFF);
            push_simulated_frame(now_ns, static_cast<uint8_t>(frame_counter % 4),
                                 synthetic_pixels.data(), synthetic_pixels.size());

            frame_counter++;
            std::this_thread::sleep_until(t_next);
        }
    });
}

void VirtualFrameGrabber::stop_autonomous_streamer() {
    if (streamer_running_.load(std::memory_order_relaxed)) {
        streamer_running_.store(false, std::memory_order_release);
        if (streamer_thread_.joinable()) {
            streamer_thread_.join();
        }
    }
}

} // namespace SurgicalCore::HAL
