#include "sensor_multiplexer_ring.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>

namespace SurgicalCore::HAL {

uint64_t SensorMultiplexerRing::monotonic_now_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

SensorMultiplexerRing::SensorMultiplexerRing() {
    for (size_t i = 0; i < kMaxSlots; ++i) {
        fast_drivers_[i].store(nullptr, std::memory_order_relaxed);
        slot_max_staleness_ns_[i].store(kDefaultMaxStalenessNs, std::memory_order_relaxed);
        slot_last_fresh_ns_[i].store(0, std::memory_order_relaxed);
        slot_armed_since_ns_[i].store(0, std::memory_order_relaxed);
        slot_has_frame_[i].store(false, std::memory_order_relaxed);
        slot_rings_[i] = std::make_unique<LockFreeRingBuffer<SensorFrameHeader, kSlotRingCapacity>>();
    }
    for (size_t i = 0; i < kSnapshotBuffers; ++i) {
        snapshot_seqs_[i].store(0, std::memory_order_relaxed);
    }
}

void SensorMultiplexerRing::publish_snapshot_lockfree(const FusedMultimodalSnapshot& snap) noexcept {
    const uint64_t gen = write_gen_.fetch_add(1, std::memory_order_relaxed) + 1ULL;
    const uint32_t idx = static_cast<uint32_t>(gen & (kSnapshotBuffers - 1U));
    const uint64_t odd_seq  = (gen << 1) | 1ULL;
    const uint64_t even_seq = (gen + 1ULL) << 1;

    snapshot_seqs_[idx].store(odd_seq, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_acq_rel);
    snapshot_bufs_[idx] = snap;
    std::atomic_thread_fence(std::memory_order_release);
    snapshot_seqs_[idx].store(even_seq, std::memory_order_release);
    published_buf_idx_.store(idx, std::memory_order_release);
}

bool SensorMultiplexerRing::register_sensor(uint8_t slot_id, std::shared_ptr<ISensorDriver> driver) {
    if (slot_id >= kMaxSlots || !driver) {
        return false;
    }
    std::lock_guard<std::mutex> lock(config_mutex_);
    if (owned_drivers_[slot_id]) {
        retired_drivers_.push_back(std::move(owned_drivers_[slot_id]));
    }
    ISensorDriver* raw = driver.get();
    owned_drivers_[slot_id] = std::move(driver);
    slot_rings_[slot_id]->reset();
    slot_has_frame_[slot_id].store(false, std::memory_order_release);
    slot_last_fresh_ns_[slot_id].store(0, std::memory_order_release);
    slot_armed_since_ns_[slot_id].store(monotonic_now_ns(), std::memory_order_release);
    fast_drivers_[slot_id].store(raw, std::memory_order_release);
    active_mask_.fetch_or(static_cast<uint8_t>(1U << slot_id), std::memory_order_acq_rel);
    return true;
}

bool SensorMultiplexerRing::unregister_sensor(uint8_t slot_id) {
    if (slot_id >= kMaxSlots) {
        return false;
    }
    std::lock_guard<std::mutex> lock(config_mutex_);
    fast_drivers_[slot_id].store(nullptr, std::memory_order_release);
    active_mask_.fetch_and(static_cast<uint8_t>(~(1U << slot_id)), std::memory_order_acq_rel);
    if (owned_drivers_[slot_id]) {
        owned_drivers_[slot_id]->stop();
        retired_drivers_.push_back(std::move(owned_drivers_[slot_id]));
    }
    slot_rings_[slot_id]->reset();
    slot_has_frame_[slot_id].store(false, std::memory_order_release);
    slot_last_fresh_ns_[slot_id].store(0, std::memory_order_release);
    slot_armed_since_ns_[slot_id].store(0, std::memory_order_release);
    return true;
}

std::shared_ptr<ISensorDriver> SensorMultiplexerRing::get_sensor(uint8_t slot_id) const {
    if (slot_id >= kMaxSlots) {
        return nullptr;
    }
    std::lock_guard<std::mutex> lock(config_mutex_);
    return owned_drivers_[slot_id];
}

uint8_t SensorMultiplexerRing::active_slot_mask() const noexcept {
    return active_mask_.load(std::memory_order_acquire);
}

void SensorMultiplexerRing::set_slot_max_staleness_ns(uint64_t ttl_ns) noexcept {
    for (size_t i = 0; i < kMaxSlots; ++i) {
        slot_max_staleness_ns_[i].store(ttl_ns, std::memory_order_release);
    }
}

bool SensorMultiplexerRing::set_slot_max_staleness_ns(uint8_t slot_id, uint64_t ttl_ns) noexcept {
    if (slot_id >= kMaxSlots) {
        return false;
    }
    slot_max_staleness_ns_[slot_id].store(ttl_ns, std::memory_order_release);
    return true;
}

uint64_t SensorMultiplexerRing::get_slot_max_staleness_ns(uint8_t slot_id) const noexcept {
    if (slot_id >= kMaxSlots) {
        return 0;
    }
    return slot_max_staleness_ns_[slot_id].load(std::memory_order_acquire);
}

bool SensorMultiplexerRing::start_all() {
    std::lock_guard<std::mutex> lock(config_mutex_);
    const uint64_t now_ns = monotonic_now_ns();
    bool all_ok = true;
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        if (owned_drivers_[i]) {
            slot_armed_since_ns_[i].store(now_ns, std::memory_order_release);
            if (!owned_drivers_[i]->start()) {
                all_ok = false;
            }
        }
    }
    return all_ok;
}

void SensorMultiplexerRing::stop_all() {
    std::lock_guard<std::mutex> lock(config_mutex_);
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        if (owned_drivers_[i]) {
            owned_drivers_[i]->stop();
        }
    }
}

uint32_t SensorMultiplexerRing::poll_and_fuse_tick() {
    return poll_and_fuse_tick_at(monotonic_now_ns());
}

uint32_t SensorMultiplexerRing::poll_and_fuse_tick_at(uint64_t tick_clock_ns) {
    uint32_t newly_ingested = 0;

    for (uint8_t slot = 0; slot < kMaxSlots; ++slot) {
        ISensorDriver* drv = fast_drivers_[slot].load(std::memory_order_acquire);
        if (!drv || !drv->is_running()) {
            continue;
        }

        uint64_t armed_ns = slot_armed_since_ns_[slot].load(std::memory_order_relaxed);
        if (armed_ns == 0ULL || armed_ns > tick_clock_ns) {
            slot_armed_since_ns_[slot].store(tick_clock_ns, std::memory_order_relaxed);
        }

        // Drain available frames up to deterministic WCET budget (kSlotRingCapacity) so latest_slot_headers_[slot]
        // reflects freshest real-time state without risking unbounded spin on continuous synchronous sources.
        const bool is_virtual_twin = (dynamic_cast<IVirtualSensorTwin*>(drv) != nullptr);
        const uint32_t max_drain_budget = is_virtual_twin ? 1U : static_cast<uint32_t>(kSlotRingCapacity);
        uint32_t slot_drained = 0U;
        SensorFrameHeader hdr{};
        while (slot_drained < max_drain_budget && drv->poll_next_frame(hdr)) {
            ++slot_drained;
            hdr.slot_id = slot;
            if (hdr.hw_timestamp_ns == 0ULL) {
                hdr.hw_timestamp_ns = tick_clock_ns;
            }
            latest_slot_headers_[slot] = hdr;
            slot_has_frame_[slot].store(true, std::memory_order_release);

            // If header timestamp is in the same monotonic clock domain (within 10s), honor older hw_timestamp_ns
            uint64_t fresh_ref_ns = tick_clock_ns;
            if (hdr.hw_timestamp_ns <= tick_clock_ns &&
                (tick_clock_ns - hdr.hw_timestamp_ns) < 10'000'000'000ULL) {
                fresh_ref_ns = hdr.hw_timestamp_ns;
            }
            slot_last_fresh_ns_[slot].store(fresh_ref_ns, std::memory_order_release);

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
            total_frames_ingested_.fetch_add(1, std::memory_order_relaxed);
        }
    }

    FusedMultimodalSnapshot next{};
    next.total_frames_ingested   = total_frames_ingested_.load(std::memory_order_relaxed);
    next.min_tracking_confidence = 1.0f;
    next.ecg_rwave_in_window     = true;
    next.stale_slot_mask         = 0;
    next.has_stale_critical_sensor = false;

    float max_pose_norm_sq = -1.0f;

    for (uint8_t slot = 0; slot < kMaxSlots; ++slot) {
        ISensorDriver* drv = fast_drivers_[slot].load(std::memory_order_acquire);
        if (!drv) {
            continue;
        }

        const bool has_frame = slot_has_frame_[slot].load(std::memory_order_acquire);
        const bool running   = drv->is_running();
        const uint64_t ttl_ns = slot_max_staleness_ns_[slot].load(std::memory_order_acquire);

        bool slot_is_stale = false;
        if (ttl_ns > 0ULL) {
            if (has_frame) {
                const uint64_t last_fresh = slot_last_fresh_ns_[slot].load(std::memory_order_acquire);
                if (!running || (tick_clock_ns > last_fresh && (tick_clock_ns - last_fresh) > ttl_ns)) {
                    slot_is_stale = true;
                }
            } else if (running) {
                const uint64_t armed_since = slot_armed_since_ns_[slot].load(std::memory_order_acquire);
                if (armed_since > 0ULL && tick_clock_ns > armed_since && (tick_clock_ns - armed_since) > ttl_ns) {
                    slot_is_stale = true;
                }
            }
        }

        if (slot_is_stale) {
            next.stale_slot_mask = static_cast<uint8_t>(next.stale_slot_mask | (1U << slot));
            next.has_stale_critical_sensor = true;
            next.min_tracking_confidence   = 0.0f; // Zero confidence contribution on stale sensor!
            if (drv->modality() == SensorModality::FORCE_BIO_TELEMETRY ||
                (has_frame && !latest_slot_headers_[slot].ecg_rwave_in_window)) {
                next.ecg_rwave_in_window = false;
            }
            continue;
        }

        if (!has_frame) {
            continue;
        }

        ++next.active_slot_count;
        const auto& hdr = latest_slot_headers_[slot];
        next.latest_timestamp_ns     = std::max(next.latest_timestamp_ns, hdr.hw_timestamp_ns);
        next.min_tracking_confidence = std::min(next.min_tracking_confidence, hdr.confidence);
        next.peak_force_newtons      = std::max(next.peak_force_newtons, hdr.force_newtons);
        if (!hdr.ecg_rwave_in_window) {
            next.ecg_rwave_in_window = false;
        }

        const float norm_sq =
            hdr.pose_delta_um[0] * hdr.pose_delta_um[0] +
            hdr.pose_delta_um[1] * hdr.pose_delta_um[1] +
            hdr.pose_delta_um[2] * hdr.pose_delta_um[2];
        if (norm_sq > max_pose_norm_sq) {
            max_pose_norm_sq               = norm_sq;
            next.fused_pose_delta_um[0]    = hdr.pose_delta_um[0];
            next.fused_pose_delta_um[1]    = hdr.pose_delta_um[1];
            next.fused_pose_delta_um[2]    = hdr.pose_delta_um[2];
            next.fused_displacement_norm_um = std::sqrt(norm_sq);
        }

        if (drv->is_volumetric() && hdr.zero_copy_data_ptr != nullptr && hdr.data_bytes > 0) {
            if (!next.has_volumetric_frame) {
                next.has_volumetric_frame = true;
                next.primary_volume       = hdr;
            } else if (!next.has_secondary_volume) {
                next.has_secondary_volume = true;
                next.secondary_volume     = hdr;
            }
        }
    }

    publish_snapshot_lockfree(next);
    return newly_ingested;
}

bool SensorMultiplexerRing::pop_slot_frame(uint8_t slot_id, SensorFrameHeader& out_frame) noexcept {
    if (slot_id >= kMaxSlots) {
        return false;
    }
    const auto* ptr = slot_rings_[slot_id]->peek();
    if (!ptr) {
        return false;
    }
    out_frame = *ptr;
    slot_rings_[slot_id]->consume();
    return true;
}

FusedMultimodalSnapshot SensorMultiplexerRing::get_fused_snapshot() const noexcept {
    for (int attempt = 0; attempt < 16; ++attempt) {
        const uint32_t idx = published_buf_idx_.load(std::memory_order_acquire);
        const uint64_t s1  = snapshot_seqs_[idx].load(std::memory_order_acquire);
        if ((s1 & 1ULL) != 0ULL) {
            continue;
        }
        FusedMultimodalSnapshot snap = snapshot_bufs_[idx];
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint64_t s2 = snapshot_seqs_[idx].load(std::memory_order_acquire);
        if (s1 == s2) {
            return snap;
        }
    }
    return snapshot_bufs_[published_buf_idx_.load(std::memory_order_acquire)];
}

void SensorMultiplexerRing::reset() {
    std::lock_guard<std::mutex> lock(config_mutex_);
    const uint64_t now_ns = monotonic_now_ns();
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        slot_rings_[i]->reset();
        slot_has_frame_[i].store(false, std::memory_order_release);
        slot_last_fresh_ns_[i].store(0, std::memory_order_release);
        slot_armed_since_ns_[i].store(now_ns, std::memory_order_release);
        latest_slot_headers_[i] = SensorFrameHeader{};
    }
    total_frames_ingested_.store(0, std::memory_order_relaxed);
    publish_snapshot_lockfree(FusedMultimodalSnapshot{});
}

} // namespace SurgicalCore::HAL
