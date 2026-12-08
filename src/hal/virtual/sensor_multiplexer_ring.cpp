#include "sensor_multiplexer_ring.hpp"
#include <algorithm>
#include <cmath>

namespace SurgicalCore::HAL {

SensorMultiplexerRing::SensorMultiplexerRing() {
    for (size_t i = 0; i < kMaxSlots; ++i) {
        slot_rings_[i] = std::make_unique<LockFreeRingBuffer<SensorFrameHeader, kSlotRingCapacity>>();
        slot_has_frame_[i] = false;
    }
}

bool SensorMultiplexerRing::register_sensor(uint8_t slot_id, std::shared_ptr<ISensorDriver> driver) {
    if (slot_id >= kMaxSlots || !driver) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    drivers_[slot_id] = std::move(driver);
    slot_rings_[slot_id]->reset();
    slot_has_frame_[slot_id] = false;
    return true;
}

bool SensorMultiplexerRing::unregister_sensor(uint8_t slot_id) {
    if (slot_id >= kMaxSlots) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (drivers_[slot_id]) {
        drivers_[slot_id]->stop();
    }
    drivers_[slot_id].reset();
    slot_rings_[slot_id]->reset();
    slot_has_frame_[slot_id] = false;
    return true;
}

std::shared_ptr<ISensorDriver> SensorMultiplexerRing::get_sensor(uint8_t slot_id) const {
    if (slot_id >= kMaxSlots) {
        return nullptr;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return drivers_[slot_id];
}

uint8_t SensorMultiplexerRing::active_slot_mask() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    uint8_t mask = 0;
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        if (drivers_[i] != nullptr) {
            mask = static_cast<uint8_t>(mask | (1U << i));
        }
    }
    return mask;
}

bool SensorMultiplexerRing::start_all() {
    std::lock_guard<std::mutex> lock(mutex_);
    bool all_ok = true;
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        if (drivers_[i]) {
            if (!drivers_[i]->start()) {
                all_ok = false;
            }
        }
    }
    return all_ok;
}

void SensorMultiplexerRing::stop_all() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        if (drivers_[i]) {
            drivers_[i]->stop();
        }
    }
}

uint32_t SensorMultiplexerRing::poll_and_fuse_tick() {
    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t newly_ingested = 0;

    for (uint8_t slot = 0; slot < kMaxSlots; ++slot) {
        auto& drv = drivers_[slot];
        if (!drv || !drv->is_running()) {
            continue;
        }

        SensorFrameHeader hdr{};
        if (drv->poll_next_frame(hdr)) {
            hdr.slot_id = slot;
            latest_slot_headers_[slot] = hdr;
            slot_has_frame_[slot] = true;

            // Push into per-slot SPSC ring (drop oldest if ring is full to keep freshest real-time data)
            auto* write_slot = slot_rings_[slot]->claim_write_slot();
            if (!write_slot) {
                slot_rings_[slot]->consume();
                write_slot = slot_rings_[slot]->claim_write_slot();
            }
            if (write_slot) {
                *write_slot = hdr;
                slot_rings_[slot]->commit_write_slot();
            }

            ++newly_ingested;
            ++fused_snapshot_.total_frames_ingested;
        }
    }

    // Recompute deterministic fused snapshot across all active slots with valid frames
    FusedMultimodalSnapshot next{};
    next.total_frames_ingested = fused_snapshot_.total_frames_ingested;
    next.min_tracking_confidence = 1.0f;
    next.ecg_rwave_in_window = true;

    float max_pose_norm_sq = -1.0f;

    for (uint8_t slot = 0; slot < kMaxSlots; ++slot) {
        if (!drivers_[slot] || !slot_has_frame_[slot]) {
            continue;
        }

        ++next.active_slot_count;
        const auto& hdr = latest_slot_headers_[slot];
        next.latest_timestamp_ns = std::max(next.latest_timestamp_ns, hdr.hw_timestamp_ns);
        next.min_tracking_confidence = std::min(next.min_tracking_confidence, hdr.confidence);
        next.peak_force_newtons = std::max(next.peak_force_newtons, hdr.force_newtons);
        if (!hdr.ecg_rwave_in_window) {
            next.ecg_rwave_in_window = false;
        }

        // Conservative worst-case pose displacement across registered pose/volumetric sensors
        const float norm_sq =
            hdr.pose_delta_um[0] * hdr.pose_delta_um[0] +
            hdr.pose_delta_um[1] * hdr.pose_delta_um[1] +
            hdr.pose_delta_um[2] * hdr.pose_delta_um[2];
        if (norm_sq > max_pose_norm_sq) {
            max_pose_norm_sq = norm_sq;
            next.fused_pose_delta_um[0] = hdr.pose_delta_um[0];
            next.fused_pose_delta_um[1] = hdr.pose_delta_um[1];
            next.fused_pose_delta_um[2] = hdr.pose_delta_um[2];
            next.fused_displacement_norm_um = std::sqrt(norm_sq);
        }

        if (drivers_[slot]->is_volumetric() && hdr.zero_copy_data_ptr != nullptr && hdr.data_bytes > 0) {
            if (!next.has_volumetric_frame) {
                next.has_volumetric_frame = true;
                next.primary_volume = hdr;
            } else if (!next.has_secondary_volume) {
                next.has_secondary_volume = true;
                next.secondary_volume = hdr;
            }
        }
    }

    fused_snapshot_ = next;
    return newly_ingested;
}

bool SensorMultiplexerRing::pop_slot_frame(uint8_t slot_id, SensorFrameHeader& out_frame) {
    if (slot_id >= kMaxSlots) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const auto* ptr = slot_rings_[slot_id]->peek();
    if (!ptr) {
        return false;
    }
    out_frame = *ptr;
    slot_rings_[slot_id]->consume();
    return true;
}

FusedMultimodalSnapshot SensorMultiplexerRing::get_fused_snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fused_snapshot_;
}

void SensorMultiplexerRing::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        slot_rings_[i]->reset();
        slot_has_frame_[i] = false;
    }
    fused_snapshot_ = FusedMultimodalSnapshot{};
}

} // namespace SurgicalCore::HAL
