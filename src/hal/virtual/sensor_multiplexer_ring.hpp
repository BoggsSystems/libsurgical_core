#pragma once

#include "lockfree_ring_buffer.hpp"
#include "sensor_driver_interface.hpp"
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>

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
    uint32_t          active_slot_count{0};
    uint64_t          total_frames_ingested{0};
};

/**
 * @brief 8-Slot Multi-Modal Sensor Multiplexer & Lock-Free Ring Aggregator.
 *
 * Fuses asynchronous 3D volumetric imaging sensors (OCT, 3D Phased-Array Ultrasound,
 * Stereo RGB-D + 5-ALA Fluorescence, IVUS) with high-rate 6-DoF optical pose, contact
 * force, and cardiac R-wave ECG telemetry slots into a deterministic snapshot.
 */
class SensorMultiplexerRing {
public:
    static constexpr uint8_t kMaxSlots = 8;
    static constexpr size_t  kSlotRingCapacity = 32;

    SensorMultiplexerRing();
    ~SensorMultiplexerRing() = default;

    SensorMultiplexerRing(const SensorMultiplexerRing&) = delete;
    SensorMultiplexerRing& operator=(const SensorMultiplexerRing&) = delete;

    bool register_sensor(uint8_t slot_id, std::shared_ptr<ISensorDriver> driver);
    bool unregister_sensor(uint8_t slot_id);
    [[nodiscard]] std::shared_ptr<ISensorDriver> get_sensor(uint8_t slot_id) const;
    [[nodiscard]] uint8_t active_slot_mask() const noexcept;

    bool start_all();
    void stop_all();

    /// Polls all registered running sensor slots (0..7) and updates the fused multi-modal state.
    /// Returns the number of new sensor frames ingested on this tick.
    uint32_t poll_and_fuse_tick();

    /// Retrieves the oldest unread frame from a specific slot's SPSC ring buffer.
    bool pop_slot_frame(uint8_t slot_id, SensorFrameHeader& out_frame);

    [[nodiscard]] FusedMultimodalSnapshot get_fused_snapshot() const;
    void reset();

private:
    mutable std::mutex mutex_;
    std::array<std::shared_ptr<ISensorDriver>, kMaxSlots> drivers_{};
    std::array<std::unique_ptr<LockFreeRingBuffer<SensorFrameHeader, kSlotRingCapacity>>, kMaxSlots> slot_rings_{};
    std::array<SensorFrameHeader, kMaxSlots> latest_slot_headers_{};
    std::array<bool, kMaxSlots> slot_has_frame_{};
    FusedMultimodalSnapshot fused_snapshot_{};
};

} // namespace SurgicalCore::HAL
