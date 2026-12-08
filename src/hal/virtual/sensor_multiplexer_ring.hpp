#pragma once

#include "lockfree_ring_buffer.hpp"
#include "sensor_driver_interface.hpp"
#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

namespace SurgicalCore::HAL {

struct FusedMultimodalSnapshot {
    bool              has_volumetric_frame{false};
    SensorFrameHeader primary_volume{};
    bool              has_secondary_volume{false};
    SensorFrameHeader secondary_volume{};

    uint64_t          latest_timestamp_ns{0};
    float             fused_pose_delta_um[3]{0.0f, 0.0f, 0.0f};
    float             fused_displacement_norm_um{0.0f};
    float             min_tracking_confidence{1.0f};
    float             peak_force_newtons{0.0f};
    bool              ecg_rwave_in_window{true};
    uint8_t           stale_slot_mask{0};
    bool              has_stale_critical_sensor{false};
    uint32_t          active_slot_count{0};
    uint64_t          total_frames_ingested{0};
};

/**
 * @brief 8-Slot Multi-Modal Sensor Multiplexer, Lock-Free Ring Aggregator & Staleness Watchdog.
 *
 * Fuses asynchronous 3D volumetric imaging sensors (OCT, 3D Phased-Array Ultrasound,
 * Stereo RGB-D + NIR Fluorescence, IVUS) with high-rate 6-DoF optical pose, contact
 * force, and cardiac R-wave ECG telemetry slots into a lock-free versioned snapshot.
 *
 * Enforces configurable per-slot `max_staleness_ns` TTL expiration (default 50 ms):
 * any active registered slot failing to produce a fresh frame within its TTL sets its
 * bit in `stale_slot_mask`, sets `has_stale_critical_sensor = true`, zeros its confidence
 * contribution (`min_tracking_confidence = 0.0f`), and forces `ecg_rwave_in_window = false`
 * if an ECG/Bio telemetry slot expires.
 */
class SensorMultiplexerRing {
public:
    static constexpr uint8_t  kMaxSlots                 = 8;
    static constexpr size_t   kSlotRingCapacity         = 32;
    static constexpr uint64_t kDefaultMaxStalenessNs    = 50'000'000ULL; // 50 ms default TTL
    static constexpr size_t   kSnapshotBuffers          = 8;

    SensorMultiplexerRing();
    ~SensorMultiplexerRing() = default;

    SensorMultiplexerRing(const SensorMultiplexerRing&) = delete;
    SensorMultiplexerRing& operator=(const SensorMultiplexerRing&) = delete;

    bool register_sensor(uint8_t slot_id, std::shared_ptr<ISensorDriver> driver);
    bool unregister_sensor(uint8_t slot_id);
    [[nodiscard]] std::shared_ptr<ISensorDriver> get_sensor(uint8_t slot_id) const;
    [[nodiscard]] uint8_t active_slot_mask() const noexcept;

    /// Sets max_staleness_ns TTL across all 8 sensor slots (0 = disable TTL expiration).
    void set_slot_max_staleness_ns(uint64_t ttl_ns) noexcept;
    void set_max_staleness_ns(uint64_t ttl_ns) noexcept { set_slot_max_staleness_ns(ttl_ns); }

    /// Sets max_staleness_ns TTL for a specific sensor slot (0..7).
    bool set_slot_max_staleness_ns(uint8_t slot_id, uint64_t ttl_ns) noexcept;
    [[nodiscard]] uint64_t get_slot_max_staleness_ns(uint8_t slot_id) const noexcept;

    bool start_all();
    void stop_all();

    /// Lock-free hot path: polls all registered running sensor slots (0..7), enforces TTL
    /// staleness watchdogs using steady_clock::now(), and publishes a fused snapshot.
    uint32_t poll_and_fuse_tick();

    /// Deterministic clock overload for cycle/timestamp-accurate staleness simulation.
    uint32_t poll_and_fuse_tick_at(uint64_t tick_clock_ns);

    /// Lock-free consumer: retrieves oldest unread frame from a specific slot's SPSC ring.
    bool pop_slot_frame(uint8_t slot_id, SensorFrameHeader& out_frame) noexcept;

    /// Lock-free reader: returns tear-free latest FusedMultimodalSnapshot without mutexes.
    [[nodiscard]] FusedMultimodalSnapshot get_fused_snapshot() const noexcept;

    void reset();

private:
    static uint64_t monotonic_now_ns() noexcept;
    void publish_snapshot_lockfree(const FusedMultimodalSnapshot& snap) noexcept;

    // Cold-path registration mutex (never acquired in poll_and_fuse_tick / get_fused_snapshot / pop_slot_frame)
    mutable std::mutex config_mutex_;
    std::array<std::shared_ptr<ISensorDriver>, kMaxSlots> owned_drivers_{};
    std::vector<std::shared_ptr<ISensorDriver>> retired_drivers_{};

    // Lock-free hot-path atomic driver table & per-slot SPSC rings
    std::array<std::atomic<ISensorDriver*>, kMaxSlots> fast_drivers_{};
    std::atomic<uint8_t> active_mask_{0};
    std::array<std::atomic<uint64_t>, kMaxSlots> slot_max_staleness_ns_{};
    std::array<std::atomic<uint64_t>, kMaxSlots> slot_last_fresh_ns_{};
    std::array<std::atomic<uint64_t>, kMaxSlots> slot_armed_since_ns_{};
    std::array<std::atomic<bool>, kMaxSlots>     slot_has_frame_{};

    std::array<std::unique_ptr<LockFreeRingBuffer<SensorFrameHeader, kSlotRingCapacity>>, kMaxSlots> slot_rings_{};
    std::array<SensorFrameHeader, kMaxSlots> latest_slot_headers_{};

    // Lock-free multi-buffer SeqLock ring for FusedMultimodalSnapshot
    std::array<FusedMultimodalSnapshot, kSnapshotBuffers> snapshot_bufs_{};
    std::array<std::atomic<uint64_t>, kSnapshotBuffers>   snapshot_seqs_{};
    std::atomic<uint32_t>                                 published_buf_idx_{0};
    std::atomic<uint64_t>                                 write_gen_{0};
    std::atomic<uint64_t>                                 total_frames_ingested_{0};
};

} // namespace SurgicalCore::HAL
