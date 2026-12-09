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

/// SC-200 REV 2.2 PCIe link snapshot (Artix-7 TE0712-02: Gen2 5.0 GT/s, x1/x2/x4, default x4).
struct PcieLinkInfo {
    float speed_gts{0.0f};         ///< Negotiated speed (2.5 = Gen1 degraded, 5.0 = Gen2 contract)
    uint32_t width{0};             ///< Negotiated lane width (1, 2, 4)
    float max_speed_gts{0.0f};     ///< Endpoint-capable speed (LNKCAP), 0 if unknown
    uint32_t max_width{0};         ///< Endpoint-capable width (LNKCAP), 0 if unknown
    uint32_t expected_width{4};    ///< Expected lane width for this build
    bool gen2_ok{false};           ///< speed_gts >= 5.0
    bool degraded{false};          ///< Gen1 or narrower than expected_width (only meaningful if valid)
    bool override_allowed{false};  ///< Degraded link tolerated by explicit override
    bool emulated{false};          ///< Kernel emulate_without_hw mode (nominal values)
    bool valid{false};             ///< false = link state could not be determined
    std::string source{"unavailable"}; ///< "ioctl", "sysfs" or "unavailable"
};

class LinuxFPGABus : public IFPGABus {
public:
    /// Environment override equivalent to allow_degraded_link=true (bench use only).
    static constexpr const char* kAllowDegradedLinkEnv = "SURGICAL_FPGA_ALLOW_DEGRADED_LINK";
    /// Optional PCI BDF (e.g. "0000:01:00.0") for the sysfs link fallback.
    static constexpr const char* kPciBdfEnv = "SURGICAL_FPGA_PCI_BDF";

    explicit LinuxFPGABus(const std::string& dev_node = "/dev/surgical_fpga0");
    /// As above; allow_degraded_link=true tolerates a Gen1 / narrow link at startup.
    LinuxFPGABus(const std::string& dev_node, bool allow_degraded_link);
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

    // SC-200 REV 2.2 PCIe Gen2 link status (ioctl SURGICAL_IOC_GET_LINK_INFO, sysfs fallback)
    PcieLinkInfo get_pcie_link_info();
    /// Re-evaluates the link; returns false if degraded (Gen1 / narrow) without override.
    /// Unknown link state (no driver/sysfs, external MMIO) warns but returns true.
    bool validate_pcie_link();
    bool allow_degraded_link() const noexcept { return allow_degraded_link_; }

    // SC-200 REV 2.2 57-bit DNA_PORT silicon identity (BAR0 0x08C / 0x090)
    uint64_t get_silicon_dna();
    bool silicon_dna_valid();

    // Platform-neutral helpers (unit-testable on any host)
    static float parse_sysfs_link_speed(const std::string& text) noexcept; ///< "5.0 GT/s PCIe" -> 5.0
    static PcieLinkInfo evaluate_link(float speed_gts, uint32_t width, uint32_t expected_width,
                                      bool allow_degraded) noexcept;
    static PcieLinkInfo read_sysfs_link_info(const std::string& pci_device_dir, uint32_t expected_width,
                                             bool allow_degraded);
    static bool env_allows_degraded_link() noexcept;

private:
    std::string dev_path_;
    int fd_{-1};
    volatile uint32_t* bar0_mmap_{nullptr};
    size_t bar0_size_{4096};
    bool owns_mmap_{false};
    bool allow_degraded_link_{false};

    void open_device();
    void close_device() noexcept;

    mutable std::mutex queue_mutex_;
    std::queue<GalvoCommand> galvo_queue_;
    std::atomic<uint32_t> executed_commands_{0};
    std::atomic<uint8_t> rolling_seq_{0};

    bool is_bar0_interlock_clear_unlocked() const noexcept;
};

} // namespace SurgicalCore::HAL
