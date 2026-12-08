#pragma once

#include "actuator_driver_interface.hpp"
#include "fpga_bus_interface.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <queue>
#include <string>

namespace SurgicalCore::HAL {

class LinuxFPGABus : public IFPGABus {
public:
    explicit LinuxFPGABus(const std::string& dev_node = "/dev/surgical_fpga0");
    explicit LinuxFPGABus(volatile uint32_t* external_bar0_mmio, size_t bar0_bytes = 4096);
    ~LinuxFPGABus() override;

    bool is_connected() const noexcept { return bar0_mmap_ != nullptr; }

    uint32_t read_reg32(uint32_t offset) override;
    void write_reg32(uint32_t offset, uint32_t value) override;

    // Direct 64-bit Multi-PHY BAR0 FIFO push (writes 0x040 REG_FIFO_PUSH_LO -> 0x044 REG_FIFO_PUSH_HI)
    bool push_actuator_frame64(uint64_t packed_frame64);
    bool submit_actuator_setpoint(ActuatorPhyId phy, const ActuatorSetpoint& setpoint);

    bool submit_galvo_command(const GalvoCommand& cmd) override;
    bool submit_galvo_burst(const std::vector<GalvoCommand>& cmds) override;
    uint32_t get_galvo_queue_depth() const override;
    void flush_galvo_queue() override;
    CraterTelemetry get_crater_telemetry() override;

    void feed_watchdog(uint64_t timestamp_ns) override;
    InterlockStatus get_interlock_status() override;
    void trip_interlock(InterlockCause cause) override;
    bool reset_interlock() override;

    // Direct hardware MSI interrupt wait via poll()/read()
    int wait_interrupt_ms(int timeout_ms = 100);

private:
    std::string dev_path_;
    int fd_{-1};
    volatile uint32_t* bar0_mmap_{nullptr};
    size_t bar0_size_{4096};
    bool owns_mmap_{false};

    mutable std::mutex queue_mutex_;
    std::queue<GalvoCommand> galvo_queue_;
    std::atomic<uint32_t> executed_commands_{0};
    std::atomic<uint8_t> rolling_seq_{0};

    bool is_bar0_interlock_clear_unlocked() const noexcept;
};

} // namespace SurgicalCore::HAL
