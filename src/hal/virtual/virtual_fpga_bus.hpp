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
    void set_simulated_shutter_stuck(bool stuck) override {
        shutter_stuck_open_.store(stuck, std::memory_order_release);
    }
    void set_ecg_rwave_window_ok(bool ok) override {
        ecg_rwave_ok_.store(ok, std::memory_order_release);
    }
    [[nodiscard]] bool get_ecg_rwave_window_ok() const override {
        return ecg_rwave_ok_.load(std::memory_order_acquire);
    }
    bool complete_post_ablation_flush(float flush_duration_s, float ulpa_flow_lpm) override;

    // Simulation inspection utilities
    [[nodiscard]] uint32_t get_executed_command_count() const {
        return executed_commands_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint32_t get_fifo_frames_pushed() const {
        return fifo_frames_pushed_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint32_t get_phy_frames_dispatched(uint8_t phy_id) const override {
        if (phy_id < phy_frames_dispatched_.size()) {
            return phy_frames_dispatched_[phy_id].load(std::memory_order_relaxed);
        }
        return 0;
    }
    [[nodiscard]] uint64_t get_last_pushed_frame64() const {
        return last_pushed_frame64_.load(std::memory_order_acquire);
    }
    void set_watchdog_timeout_ms(uint32_t timeout_ms) override {
        watchdog_timeout_ms_.store(timeout_ms, std::memory_order_release);
    }

    [[nodiscard]] const char* backend_name() const noexcept override { return "VirtualFPGABus"; }

    /// Virtual BAR0 mirror of the physical 24V E-Stop loop (REG_ESTOP_STATE).
    void set_estop_loop_closed(bool closed_ok) override {
        registers_[FPGARegisters::REG_ESTOP_STATE >> 2].store(closed_ok ? 1U : 0U, std::memory_order_release);
    }

    /// Deterministic simulation DNA_PORT value exposed at BAR0 0x08C / 0x090 (read-only).
    [[nodiscard]] static constexpr uint64_t simulated_silicon_dna() noexcept {
        return SiliconDna::kSimulationDna57;
    }

private:
    static constexpr size_t RegisterCount = 64;
    std::array<std::atomic<uint32_t>, RegisterCount> registers_;

    std::atomic<uint32_t> watchdog_timeout_ms_{10};
    std::atomic<uint64_t> last_heartbeat_time_ns_{0};
    std::atomic<bool> watchdog_active_{false};
    std::atomic<bool> interlock_cleared_{true};
    std::atomic<AomGateState> aom_state_{AomGateState::BLANKED_SAFE};
    std::atomic<ShutterState> shutter_state_{ShutterState::DROPPED_SAFE};
    std::atomic<InterlockCause> latched_cause_{InterlockCause::NONE};
    std::atomic<bool> shutter_stuck_open_{false};
    std::atomic<bool> plume_flush_required_{false};
    std::atomic<bool> ecg_rwave_ok_{true};

    // Galvo / Multi-PHY Command FIFO Queue & Crater Depth Telemetry
    mutable std::mutex queue_mutex_;
    std::queue<GalvoCommand> galvo_queue_;
    std::atomic<uint32_t> executed_commands_{0};
    std::atomic<uint32_t> pending_fifo_lo_{0};
    std::atomic<uint32_t> fifo_frames_pushed_{0};
    std::atomic<uint64_t> last_pushed_frame64_{0};
    std::array<std::atomic<uint32_t>, 6> phy_frames_dispatched_{};
    std::atomic<uint32_t> crater_depth_um_{0};
    std::atomic<uint32_t> energy_delivered_uj_{0};
    std::atomic<uint32_t> vaporized_voxels_{0};

    // Watchdog background thread
    std::atomic<bool> watchdog_worker_running_{false};
    std::thread watchdog_thread_;

    void watchdog_loop();
};

} // namespace SurgicalCore::HAL
