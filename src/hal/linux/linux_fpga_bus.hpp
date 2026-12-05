#pragma once

#include "fpga_bus_interface.hpp"
#include <cstdint>
#include <string>
#include <mutex>
#include <queue>
#include <atomic>

namespace SurgicalCore::HAL {

class LinuxFPGABus : public IFPGABus {
public:
    explicit LinuxFPGABus(const std::string& dev_node = "/dev/surgical_fpga0");
    ~LinuxFPGABus() override;

    bool is_connected() const noexcept { return fd_ >= 0 && bar0_mmap_ != nullptr; }

    uint32_t read_reg32(uint32_t offset) override;
    void write_reg32(uint32_t offset, uint32_t value) override;

    bool submit_galvo_command(const GalvoCommand& cmd) override;
    bool submit_galvo_burst(const std::vector<GalvoCommand>& cmds) override;
    uint32_t get_galvo_queue_depth() const override;
    void flush_galvo_queue() override;
    CraterTelemetry get_crater_telemetry() override;

    void feed_watchdog(uint64_t timestamp_ns) override;
    InterlockStatus get_interlock_status() override;
    void trip_interlock(InterlockCause cause) override;
    bool reset_interlock() override;

    // Direct hardware interrupt wait
    int wait_interrupt_ms(int timeout_ms = 100);

private:
    std::string dev_path_;
    int fd_{-1};
    volatile uint32_t* bar0_mmap_{nullptr};
    size_t bar0_size_{65536};

    mutable std::mutex queue_mutex_;
    std::queue<GalvoCommand> galvo_queue_;
    std::atomic<uint32_t> executed_commands_{0};
};

} // namespace SurgicalCore::HAL
