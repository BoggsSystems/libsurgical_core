#include "virtual_fpga_bus.hpp"
#include <bit>
#include <chrono>

namespace SurgicalCore::HAL {

VirtualFPGABus::VirtualFPGABus(uint32_t watchdog_timeout_ms)
    : watchdog_timeout_ms_(watchdog_timeout_ms) {
    for (auto& reg : registers_) {
        reg.store(0, std::memory_order_relaxed);
    }

    // Set Magic Hardware ID "SCOR" (0x53434F52)
    registers_[FPGARegisters::REG_FPGA_MAGIC_ID >> 2].store(0x53434F52, std::memory_order_relaxed);
    // Set Firmware Version v1.0.0 (0x00010000)
    registers_[FPGARegisters::REG_FIRMWARE_VERSION >> 2].store(0x00010000, std::memory_order_relaxed);
    // E-Stop initially Closed/OK (1)
    registers_[FPGARegisters::REG_ESTOP_STATE >> 2].store(1, std::memory_order_relaxed);
    // Default 4-channel pneumatic manifold nominal (25.5 mmHg -> 255) & dry purge (1400 mL/min)
    registers_[FPGARegisters::REG_PNEUMATIC_CH0_MMHG >> 2].store(260, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_PNEUMATIC_CH1_MMHG >> 2].store(252, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_PNEUMATIC_CH2_MMHG >> 2].store(248, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_PNEUMATIC_CH3_MMHG >> 2].store(256, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_DRY_PURGE_MLPM >> 2].store(1400, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_MOTION_LIMIT_UM >> 2].store(100, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_MANIFOLD_VENT_ALLOW >> 2].store(1, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_MIN_SDF_UM >> 2].store(10000, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_SAFETY_FLOOR_UM >> 2].store(0, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_PACER_CYCLES >> 2].store(0, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_ACTIVE_PHY_MASK >> 2].store(0x0000003FU, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_FAULT_CLK_DELTA >> 2].store(0, std::memory_order_relaxed);
    registers_[FPGARegisters::REG_STATUS_FLAGS >> 2].store(0x0000000DU, std::memory_order_relaxed); // Ready + InterlockOK + Empty

    // SC-200 REV 2.2: 57-bit DNA_PORT identity (deterministic simulation value, dna_valid = 1)
    registers_[FPGARegisters::REG_SILICON_DNA_LO >> 2].store(
        SiliconDna::encode_lo(SiliconDna::kSimulationDna57), std::memory_order_relaxed);
    registers_[FPGARegisters::REG_SILICON_DNA_HI >> 2].store(
        SiliconDna::encode_hi(SiliconDna::kSimulationDna57, true), std::memory_order_relaxed);

    for (auto& cnt : phy_frames_dispatched_) {
        cnt.store(0, std::memory_order_relaxed);
    }

    const uint64_t now_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
    last_heartbeat_time_ns_.store(now_ns, std::memory_order_relaxed);

    // Start hardware watchdog checker thread
    watchdog_worker_running_.store(true, std::memory_order_release);
    watchdog_thread_ = std::thread(&VirtualFPGABus::watchdog_loop, this);
}

VirtualFPGABus::~VirtualFPGABus() {
    watchdog_worker_running_.store(false, std::memory_order_release);
    if (watchdog_thread_.joinable()) {
        watchdog_thread_.join();
    }
}

uint32_t VirtualFPGABus::read_reg32(uint32_t offset) {
    const size_t idx = offset >> 2;
    if (idx < RegisterCount) {
        return registers_[idx].load(std::memory_order_acquire);
    }
    return 0xFFFFFFFF;
}

void VirtualFPGABus::write_reg32(uint32_t offset, uint32_t value) {
    const size_t idx = offset >> 2;
    if (idx >= RegisterCount) return;

    // Read-only silicon identity registers (DNA_PORT) ignore host writes, matching the RTL
    if (offset == FPGARegisters::REG_SILICON_DNA_LO || offset == FPGARegisters::REG_SILICON_DNA_HI) {
        return;
    }

    // Handle special register side effects
    if (offset == FPGARegisters::REG_WATCHDOG_HEARTBEAT) {
        feed_watchdog(static_cast<uint64_t>(value));
    } else if (offset == FPGARegisters::REG_AOM_RF_STATE) {
        if (!interlock_cleared_.load(std::memory_order_acquire) && value != 0) {
            aom_state_.store(AomGateState::BLANKED_SAFE, std::memory_order_release);
            registers_[idx].store(static_cast<uint32_t>(AomGateState::BLANKED_SAFE), std::memory_order_release);
            return;
        }
        aom_state_.store(static_cast<AomGateState>(value), std::memory_order_release);
        registers_[idx].store(value, std::memory_order_release);
        if (value != static_cast<uint32_t>(AomGateState::BLANKED_SAFE)) {
            // Auto-disable Class 2 aiming beam whenever Class 4 treatment AOM is armed/pulsing
            registers_[FPGARegisters::REG_AIMING_BEAM_CTRL >> 2].store(0, std::memory_order_release);
        }
    } else if (offset == FPGARegisters::REG_MANIFOLD_VENT_ALLOW) {
        // Hardware lockout: host cannot force vacuum vent open while contaminated plume requires flush
        if (plume_flush_required_.load(std::memory_order_acquire) && value != 0) {
            registers_[idx].store(0, std::memory_order_release);
            return;
        }
        registers_[idx].store(value ? 1u : 0u, std::memory_order_release);
    } else if (offset == FPGARegisters::REG_AIMING_BEAM_CTRL) {
        // Aiming reticle only allowed when treatment AOM is blanked safe
        if (aom_state_.load(std::memory_order_acquire) != AomGateState::BLANKED_SAFE) {
            registers_[idx].store(0, std::memory_order_release);
            return;
        }
        registers_[idx].store(value, std::memory_order_release);
    } else if (offset == FPGARegisters::REG_SHUTTER_STATE) {
        // Can only arm or open shutter if interlock is cleared
        if (!interlock_cleared_.load(std::memory_order_acquire) && value != 0) {
            // Refuse opening shutter while fault is active
            registers_[idx].store(static_cast<uint32_t>(ShutterState::FAULT_TRIPPED), std::memory_order_release);
            return;
        }
        shutter_state_.store(static_cast<ShutterState>(value), std::memory_order_release);
        registers_[idx].store(value, std::memory_order_release);
    } else if (offset == FPGARegisters::REG_MOTION_DISPLACEMENT_UM) {
        registers_[idx].store(value, std::memory_order_release);
        const uint32_t limit_um = registers_[FPGARegisters::REG_MOTION_LIMIT_UM >> 2].load(std::memory_order_acquire);
        if (limit_um > 0 && value > limit_um && interlock_cleared_.load(std::memory_order_acquire)) {
            // Hardware-isolated 10 kHz OCT comparator trips 0.38 us AOM immediately when laser/shutter is armed
            if (aom_state_.load(std::memory_order_acquire) != AomGateState::BLANKED_SAFE ||
                shutter_state_.load(std::memory_order_acquire) == ShutterState::OPEN_FIRING ||
                shutter_state_.load(std::memory_order_acquire) == ShutterState::ARMED) {
                trip_interlock(InterlockCause::MOTION_WATCHDOG);
            }
        }
    } else if (offset == FPGARegisters::REG_MIN_SDF_UM || offset == FPGARegisters::REG_SAFETY_FLOOR_UM) {
        registers_[idx].store(value, std::memory_order_release);
        const int32_t min_sdf = static_cast<int32_t>(
            registers_[FPGARegisters::REG_MIN_SDF_UM >> 2].load(std::memory_order_acquire)
        );
        const int32_t floor_um = static_cast<int32_t>(
            registers_[FPGARegisters::REG_SAFETY_FLOOR_UM >> 2].load(std::memory_order_acquire)
        );
        if (floor_um != 0 && min_sdf < floor_um && interlock_cleared_.load(std::memory_order_acquire)) {
            trip_interlock(InterlockCause::SDF_FLOOR_BREACH);
        }
    } else if (offset == FPGARegisters::REG_FIFO_PUSH_LO) {
        pending_fifo_lo_.store(value, std::memory_order_release);
        registers_[idx].store(value, std::memory_order_release);
    } else if (offset == FPGARegisters::REG_FIFO_PUSH_HI) {
        if (!interlock_cleared_.load(std::memory_order_acquire)) {
            return; // Reject BAR0 FIFO writes when interlock tripped
        }
        const uint64_t raw64 =
            (static_cast<uint64_t>(value) << 32) |
            static_cast<uint64_t>(pending_fifo_lo_.load(std::memory_order_acquire));

        const uint32_t sys_ctrl = registers_[FPGARegisters::REG_SYSTEM_CONTROL >> 2].load(std::memory_order_acquire);
        const uint32_t phy_mask = registers_[FPGARegisters::REG_ACTIVE_PHY_MASK >> 2].load(std::memory_order_acquire);
        const bool parity_check_en = ((sys_ctrl & 0x08U) != 0U) || ((phy_mask & 0x80000000U) != 0U);

        // Hardware even-parity verification over 64-bit word (1-clock cutoff, 0 stray pulses)
        if (parity_check_en && ((std::popcount(raw64) & 1) != 0)) {
            trip_interlock(InterlockCause::FRAME_PARITY_ERROR);
            return;
        }

        const uint8_t phy_id = static_cast<uint8_t>((raw64 >> 53) & 0x0FULL);
        const bool gate_active = ((raw64 >> 48) & 0x01ULL) != 0ULL;

        // Cardiac R-wave ECG window veto for IRE High-Voltage PHY (PHY 4)
        if (phy_id == 4U && gate_active && !ecg_rwave_ok_.load(std::memory_order_acquire)) {
            trip_interlock(InterlockCause::ECG_WINDOW_VETO);
            return;
        }

        // Respect active PHY enable bitmask
        if (phy_id < 6U && ((phy_mask & (1U << phy_id)) == 0U)) {
            return;
        }

        registers_[idx].store(value, std::memory_order_release);
        last_pushed_frame64_.store(raw64, std::memory_order_release);
        fifo_frames_pushed_.fetch_add(1, std::memory_order_relaxed);
        executed_commands_.fetch_add(1, std::memory_order_relaxed);
        if (phy_id < phy_frames_dispatched_.size()) {
            phy_frames_dispatched_[phy_id].fetch_add(1, std::memory_order_relaxed);
        }
        const uint32_t depth = registers_[FPGARegisters::REG_FIFO_DEPTH >> 2].fetch_add(1, std::memory_order_acq_rel) + 1;
        registers_[FPGARegisters::REG_GALVO_QUEUE_HEAD >> 2].store(depth, std::memory_order_release);

        const uint16_t power_uj = static_cast<uint16_t>(value & 0xFFFFu);
        const bool gate_and_margin = (((value >> 16) & 0x3u) == 0x3u);
        if (gate_and_margin && power_uj > 0) {
            energy_delivered_uj_.fetch_add(power_uj, std::memory_order_relaxed);
            vaporized_voxels_.fetch_add(1, std::memory_order_relaxed);
            plume_flush_required_.store(true, std::memory_order_release);
            registers_[FPGARegisters::REG_MANIFOLD_VENT_ALLOW >> 2].store(0, std::memory_order_release);
        }
    } else if (offset == FPGARegisters::REG_FIFO_CTRL) {
        registers_[idx].store(value, std::memory_order_release);
        if (value & 0x01u) {
            registers_[FPGARegisters::REG_FIFO_DEPTH >> 2].store(0, std::memory_order_release);
        }
    } else if (offset == FPGARegisters::REG_SYSTEM_CONTROL) {
        if (value & 0x04) { // Reset bit
            reset_interlock();
        }
        registers_[idx].store(value, std::memory_order_release);
    } else {
        registers_[idx].store(value, std::memory_order_release);
    }
}

bool VirtualFPGABus::submit_galvo_command(const GalvoCommand& cmd) {
    if (!interlock_cleared_.load(std::memory_order_acquire)) {
        return false; // Interlock active; galvo commands rejected
    }

    std::lock_guard<std::mutex> lock(queue_mutex_);
    galvo_queue_.push(cmd);
    executed_commands_.fetch_add(1, std::memory_order_relaxed);

    if (cmd.is_positive_margin) {
        energy_delivered_uj_.fetch_add(static_cast<uint32_t>(cmd.energy_uj), std::memory_order_relaxed);
        vaporized_voxels_.fetch_add(1, std::memory_order_relaxed);
        // Latch post-ablation plume purge requirement on first vaporized voxel
        plume_flush_required_.store(true, std::memory_order_release);
        registers_[FPGARegisters::REG_MANIFOLD_VENT_ALLOW >> 2].store(0, std::memory_order_release);
        uint32_t current_d = crater_depth_um_.load(std::memory_order_relaxed);
        if (current_d < 3000) {
            crater_depth_um_.store(current_d + 1, std::memory_order_relaxed);
        }
    }

    const uint32_t depth = static_cast<uint32_t>(galvo_queue_.size());
    registers_[FPGARegisters::REG_GALVO_QUEUE_HEAD >> 2].store(depth, std::memory_order_release);
    return true;
}

uint32_t VirtualFPGABus::get_galvo_queue_depth() const {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return static_cast<uint32_t>(galvo_queue_.size());
}

void VirtualFPGABus::flush_galvo_queue() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    while (!galvo_queue_.empty()) {
        galvo_queue_.pop();
    }
    registers_[FPGARegisters::REG_GALVO_QUEUE_HEAD >> 2].store(0, std::memory_order_release);
    registers_[FPGARegisters::REG_GALVO_QUEUE_TAIL >> 2].store(0, std::memory_order_release);
    registers_[FPGARegisters::REG_FIFO_DEPTH >> 2].store(0, std::memory_order_release);
}

CraterTelemetry VirtualFPGABus::get_crater_telemetry() {
    CraterTelemetry t{};
    t.crater_depth_um = crater_depth_um_.load(std::memory_order_relaxed);
    t.energy_delivered_uj = energy_delivered_uj_.load(std::memory_order_relaxed);
    t.vaporized_voxels = vaporized_voxels_.load(std::memory_order_relaxed);
    t.executed_commands = executed_commands_.load(std::memory_order_relaxed);
    t.queue_depth = get_galvo_queue_depth();
    return t;
}

void VirtualFPGABus::feed_watchdog(uint64_t timestamp_ns) {
    (void)timestamp_ns;
    const uint64_t now_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
    last_heartbeat_time_ns_.store(now_ns, std::memory_order_release);
    watchdog_active_.store(true, std::memory_order_release);
}

InterlockStatus VirtualFPGABus::get_interlock_status() {
    InterlockStatus s;
    s.is_cleared = interlock_cleared_.load(std::memory_order_acquire);
    s.aom_state = aom_state_.load(std::memory_order_acquire);
    s.shutter_state = shutter_state_.load(std::memory_order_acquire);
    s.active_fault = latched_cause_.load(std::memory_order_acquire);
    s.aom_cutoff_latency_us = 0.38f;
    s.shutter_close_time_ms = shutter_stuck_open_.load(std::memory_order_acquire) ? 6.50f : 3.80f;
    s.last_heartbeat_timestamp_ns = last_heartbeat_time_ns_.load(std::memory_order_acquire);
    s.queue_pending_commands = get_galvo_queue_depth();
    return s;
}

void VirtualFPGABus::trip_interlock(InterlockCause cause) {
    // Stage 1: Electronic AOM RF gate blanks immediately (< 1.0 us)
    aom_state_.store(AomGateState::BLANKED_SAFE, std::memory_order_release);
    registers_[FPGARegisters::REG_AOM_RF_STATE >> 2].store(
        static_cast<uint32_t>(AomGateState::BLANKED_SAFE), std::memory_order_release
    );

    // Stage 2: 24V mechanical blade drops (~3.8 ms); escalate if blade sensor stuck open (> 6.0 ms)
    const InterlockCause final_cause =
        shutter_stuck_open_.load(std::memory_order_acquire) ? InterlockCause::SHUTTER_STUCK_OPEN : cause;
    interlock_cleared_.store(false, std::memory_order_release);
    latched_cause_.store(final_cause, std::memory_order_release);
    shutter_state_.store(ShutterState::FAULT_TRIPPED, std::memory_order_release);

    registers_[FPGARegisters::REG_SHUTTER_STATE >> 2].store(
        static_cast<uint32_t>(ShutterState::FAULT_TRIPPED), std::memory_order_release
    );
    registers_[FPGARegisters::REG_INTERLOCK_CAUSE >> 2].store(
        static_cast<uint32_t>(final_cause), std::memory_order_release
    );
    registers_[FPGARegisters::REG_FAULT_CLK_DELTA >> 2].store(1U, std::memory_order_release);
    registers_[FPGARegisters::REG_STATUS_FLAGS >> 2].store(0x00000009U, std::memory_order_release); // Ready + Empty, !InterlockOK

    // Clear galvo trajectory commands for patient safety
    flush_galvo_queue();
}

bool VirtualFPGABus::reset_interlock() {
    // Cannot reset if hardware E-Stop is physically pressed/open (0) or shutter blade stuck open
    if (registers_[FPGARegisters::REG_ESTOP_STATE >> 2].load(std::memory_order_acquire) == 0 ||
        shutter_stuck_open_.load(std::memory_order_acquire)) {
        return false;
    }

    interlock_cleared_.store(true, std::memory_order_release);
    latched_cause_.store(InterlockCause::NONE, std::memory_order_release);
    aom_state_.store(AomGateState::BLANKED_SAFE, std::memory_order_release);
    shutter_state_.store(ShutterState::DROPPED_SAFE, std::memory_order_release);

    registers_[FPGARegisters::REG_AOM_RF_STATE >> 2].store(
        static_cast<uint32_t>(AomGateState::BLANKED_SAFE), std::memory_order_release
    );
    registers_[FPGARegisters::REG_SHUTTER_STATE >> 2].store(
        static_cast<uint32_t>(ShutterState::DROPPED_SAFE), std::memory_order_release
    );
    registers_[FPGARegisters::REG_INTERLOCK_CAUSE >> 2].store(0, std::memory_order_release);
    registers_[FPGARegisters::REG_FAULT_CLK_DELTA >> 2].store(0, std::memory_order_release);
    registers_[FPGARegisters::REG_MOTION_DISPLACEMENT_UM >> 2].store(0, std::memory_order_release);
    registers_[FPGARegisters::REG_STATUS_FLAGS >> 2].store(0x0000000DU, std::memory_order_release); // Ready + InterlockOK + Empty

    feed_watchdog(0);
    return true;
}

bool VirtualFPGABus::complete_post_ablation_flush(float flush_duration_s, float ulpa_flow_lpm) {
    if (aom_state_.load(std::memory_order_acquire) != AomGateState::BLANKED_SAFE) {
        return false;
    }
    if (flush_duration_s < 5.0f || ulpa_flow_lpm < 25.0f) {
        return false;
    }
    plume_flush_required_.store(false, std::memory_order_release);
    registers_[FPGARegisters::REG_MANIFOLD_VENT_ALLOW >> 2].store(1, std::memory_order_release);
    return true;
}

void VirtualFPGABus::watchdog_loop() {
    while (watchdog_worker_running_.load(std::memory_order_relaxed)) {
        if (watchdog_active_.load(std::memory_order_acquire)) {
            const uint64_t now_ns = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()
                ).count()
            );
            const uint64_t last_hb = last_heartbeat_time_ns_.load(std::memory_order_acquire);
            const uint64_t elapsed_ns = now_ns - last_hb;
            const uint64_t limit_ns = static_cast<uint64_t>(watchdog_timeout_ms_.load(std::memory_order_acquire)) * 1'000'000ULL;

            if (elapsed_ns > limit_ns && interlock_cleared_.load(std::memory_order_acquire)) {
                trip_interlock(InterlockCause::WATCHDOG_TIMEOUT);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

} // namespace SurgicalCore::HAL
