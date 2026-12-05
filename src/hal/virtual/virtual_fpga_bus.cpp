#include "virtual_fpga_bus.hpp"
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

    // Handle special register side effects
    if (offset == FPGARegisters::REG_WATCHDOG_HEARTBEAT) {
        feed_watchdog(static_cast<uint64_t>(value));
    } else if (offset == FPGARegisters::REG_SHUTTER_STATE) {
        // Can only arm or open shutter if interlock is cleared
        if (!interlock_cleared_.load(std::memory_order_acquire) && value != 0) {
            // Refuse opening shutter while fault is active
            registers_[idx].store(static_cast<uint32_t>(ShutterState::FAULT_TRIPPED), std::memory_order_release);
            return;
        }
        shutter_state_.store(static_cast<ShutterState>(value), std::memory_order_release);
        registers_[idx].store(value, std::memory_order_release);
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
    s.shutter_state = shutter_state_.load(std::memory_order_acquire);
    s.active_fault = latched_cause_.load(std::memory_order_acquire);
    s.last_heartbeat_timestamp_ns = last_heartbeat_time_ns_.load(std::memory_order_acquire);
    s.queue_pending_commands = get_galvo_queue_depth();
    return s;
}

void VirtualFPGABus::trip_interlock(InterlockCause cause) {
    interlock_cleared_.store(false, std::memory_order_release);
    latched_cause_.store(cause, std::memory_order_release);
    shutter_state_.store(ShutterState::FAULT_TRIPPED, std::memory_order_release);

    registers_[FPGARegisters::REG_SHUTTER_STATE >> 2].store(
        static_cast<uint32_t>(ShutterState::FAULT_TRIPPED), std::memory_order_release
    );
    registers_[FPGARegisters::REG_INTERLOCK_CAUSE >> 2].store(
        static_cast<uint32_t>(cause), std::memory_order_release
    );

    // Clear galvo trajectory commands for patient safety
    flush_galvo_queue();
}

bool VirtualFPGABus::reset_interlock() {
    // Cannot reset if hardware E-Stop is physically pressed/open (0)
    if (registers_[FPGARegisters::REG_ESTOP_STATE >> 2].load(std::memory_order_acquire) == 0) {
        return false;
    }

    interlock_cleared_.store(true, std::memory_order_release);
    latched_cause_.store(InterlockCause::NONE, std::memory_order_release);
    shutter_state_.store(ShutterState::DROPPED_SAFE, std::memory_order_release);

    registers_[FPGARegisters::REG_SHUTTER_STATE >> 2].store(
        static_cast<uint32_t>(ShutterState::DROPPED_SAFE), std::memory_order_release
    );
    registers_[FPGARegisters::REG_INTERLOCK_CAUSE >> 2].store(0, std::memory_order_release);

    feed_watchdog(0);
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
