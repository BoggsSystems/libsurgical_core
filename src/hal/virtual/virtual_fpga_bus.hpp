#pragma once

#include "fpga_bus_interface.hpp"
#include <array>
#include <atomic>
#include <thread>
#include <mutex>
#include <queue>
#include <chrono>

namespace SurgicalCore::HAL {

class VirtualFPGABus : public IFPGABus {
public:
    explicit VirtualFPGABus(uint32_t watchdog_timeout_ms = 10);
    ~VirtualFPGABus() override;

    uint32_t read_reg32(uint32_t offset) override;
    void write_reg32(uint32_t offset, uint32_t value) override;

    bool submit_galvo_command(const GalvoCommand& cmd) override;
    uint32_t get_galvo_queue_depth() const override;
    void flush_galvo_queue() override;
    CraterTelemetry get_crater_telemetry() override;

    void feed_watchdog(uint64_t timestamp_ns) override;
    InterlockStatus get_interlock_status() override;
    void trip_interlock(InterlockCause cause) override;
    bool reset_interlock() override;

    // Simulation inspection utilities
    [[nodiscard]] uint32_t get_executed_command_count() const {
        return executed_commands_.load(std::memory_order_relaxed);
    }
    void set_watchdog_timeout_ms(uint32_t timeout_ms) {
        watchdog_timeout_ms_.store(timeout_ms, std::memory_order_release);
    }

private:
    static constexpr size_t RegisterCount = 64;
    std::array<std::atomic<uint32_t>, RegisterCount> registers_;

    std::atomic<uint32_t> watchdog_timeout_ms_{10};
    std::atomic<uint64_t> last_heartbeat_time_ns_{0};
    std::atomic<bool> watchdog_active_{false};
    std::atomic<bool> interlock_cleared_{true};
    std::atomic<ShutterState> shutter_state_{ShutterState::DROPPED_SAFE};
    std::atomic<InterlockCause> latched_cause_{InterlockCause::NONE};

    // Galvo Command FIFO Queue & Crater Depth Telemetry
    mutable std::mutex queue_mutex_;
    std::queue<GalvoCommand> galvo_queue_;
    std::atomic<uint32_t> executed_commands_{0};
    std::atomic<uint32_t> crater_depth_um_{0};
    std::atomic<uint32_t> energy_delivered_uj_{0};
    std::atomic<uint32_t> vaporized_voxels_{0};

    // Watchdog background thread
    std::atomic<bool> watchdog_worker_running_{false};
    std::thread watchdog_thread_;

    void watchdog_loop();
};

} // namespace SurgicalCore::HAL
