#pragma once

#include "fpga_bus_interface.hpp"

#include <array>
#include <cstdint>
#include <memory>

class Vsc_artix7_pcie_top;

namespace SurgicalCore::HAL {

/**
 * @brief Cycle-accurate IFPGABus backed by the Verilator-compiled SC-200 REV 2.2 Artix-7 top level.
 *
 * The model is the full physical top `sc_artix7_pcie_top.sv` (+ `sc_pcie_axi_bridge.sv`,
 * `sc_fpga_top.sv` and every RTL submodule) built with `+define+SC200_PCIE_SIM`, where the Xilinx
 * `pcie_7x_0` hard block is replaced by the simulation-only endpoint model in
 * `hardware/rtl/pcie_7x_0_sim_stub.sv` (PCIe Gen2 5.0 GT/s, x4, 64-bit AXI4-Stream @ 125 MHz).
 *
 * Every `read_reg32()` / `write_reg32()` is a real PCIe transaction layer exchange:
 *   - write: 3DW Memory Write TLP (MWr, Fmt=2'b10, Type=5'b00000, Length=1 DW), posted, retired once
 *            the endpoint reports idle (bridge CDC handshake + AXI4-Lite B response complete);
 *   - read:  3DW Memory Read TLP (MRd, Fmt=2'b00) answered by a 2-beat Completion-with-Data TLP
 *            (CplD, Fmt=2'b10, Type=5'b01010) whose Completer ID, status, byte count, Requester ID,
 *            Tag and Lower Address are validated by this harness.
 * The 100 MHz `sys_clk` and the asynchronous 125 MHz `pcie_user_clk` are scheduled on a common
 * picosecond time base, so the Gray-coded CDC in `sc_pcie_axi_bridge` sees genuinely asynchronous
 * edges (40 ns hyper-period: 4 sys edges : 5 PCIe edges).
 */
class VerilatorFPGABus : public IFPGABus {
public:
    /// Root-Complex view of the endpoint BAR0 aperture (4 KB).
    static constexpr uint32_t kBar0Base     = 0xF000'0000U;
    static constexpr uint16_t kRequesterId  = 0x0000U;   // Root Port 00:00.0
    static constexpr uint16_t kCompleterId  = 0x0100U;   // Endpoint  01:00.0
    static constexpr uint64_t kSysHalfPs    = 5'000ULL;   // 100 MHz sys_clk
    static constexpr uint64_t kPcieHalfPs   = 4'000ULL;   // 125 MHz pcie_user_clk

    struct PcieTlpStats {
        uint64_t mwr_tlps{0};
        uint64_t mrd_tlps{0};
        uint64_t cpld_tlps{0};
        uint64_t ur_completions{0};
        uint64_t protocol_errors{0};
        uint64_t timeouts{0};
    };

    VerilatorFPGABus();
    ~VerilatorFPGABus() override;

    VerilatorFPGABus(const VerilatorFPGABus&) = delete;
    VerilatorFPGABus& operator=(const VerilatorFPGABus&) = delete;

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

    // IFPGABus backend-agnostic hooks
    [[nodiscard]] const char* backend_name() const noexcept override { return "VerilatorFPGABus"; }
    void set_watchdog_timeout_ms(uint32_t timeout_ms) override;
    [[nodiscard]] uint32_t get_phy_frames_dispatched(uint8_t phy_id) const override;
    void advance_hardware_time_ns(uint64_t duration_ns) override;
    void await_actuator_dispatch() override;
    void set_estop_loop_closed(bool closed_ok) override { set_estop_ok(closed_ok); }
    void set_foot_pedal_pressed(bool pressed) override { set_foot_pedal(pressed); }
    void set_fiber_intact(bool intact) override { set_fiber_ok(intact); }
    void set_galvo_following_error(bool fault) override;

    // Deterministic simulation controls (physical Zone-A pins of sc_artix7_pcie_top)
    void step_cycles(uint64_t cycles = 1);
    void set_estop_ok(bool closed_ok);
    void set_brake_locked_ok(bool locked_ok);
    void set_fiber_ok(bool intact);
    void set_foot_pedal(bool pressed);
    void set_simulated_shutter_stuck(bool stuck) override;
    void set_ecg_rwave_window_ok(bool ok) override;
    [[nodiscard]] bool get_ecg_rwave_window_ok() const override;

    [[nodiscard]] bool is_laser_gate_active() const noexcept;
    [[nodiscard]] bool is_shutter_24v_enabled() const noexcept;
    [[nodiscard]] bool is_saf01_fault_led_on() const noexcept;

    // PCIe Gen2 link / TLP telemetry (from the pcie_7x_0 endpoint model)
    [[nodiscard]] bool  pcie_link_up() const noexcept;
    [[nodiscard]] float pcie_link_speed_gts() const noexcept;   // 5.0 for Gen2
    [[nodiscard]] uint32_t pcie_link_width() const noexcept;    // negotiated lanes (x4)
    [[nodiscard]] uint32_t pcie_msi_count() const noexcept;
    [[nodiscard]] const PcieTlpStats& tlp_stats() const noexcept { return stats_; }

    /// Issues an MRd to an arbitrary Root-Complex bus address (used to verify BAR-miss UR handling).
    uint32_t read_bus_address(uint32_t bus_addr);

    [[nodiscard]] uint64_t cycle_count() const noexcept { return cycle_count_; }
    [[nodiscard]] uint64_t pcie_cycle_count() const noexcept { return pcie_cycle_count_; }
    [[nodiscard]] uint64_t sim_time_ps() const noexcept { return time_ps_; }
    [[nodiscard]] uint32_t requested_watchdog_timeout_ms() const noexcept { return requested_wd_ms_; }

private:
    std::unique_ptr<Vsc_artix7_pcie_top> top_;
    uint64_t time_ps_{0};
    uint64_t next_sys_edge_ps_{kSysHalfPs};
    uint64_t next_pcie_edge_ps_{kPcieHalfPs};
    bool     sys_clk_level_{false};
    bool     pcie_clk_level_{false};
    uint64_t cycle_count_{0};
    uint64_t pcie_cycle_count_{0};
    uint8_t  next_tag_{0};
    bool     simulated_shutter_stuck_{false};
    uint32_t requested_wd_ms_{10};
    std::array<uint32_t, 6> phy_dispatched_{};
    PcieTlpStats stats_{};

    void apply_feedback_pins() noexcept;
    void advance_one_edge();
    void advance_to_pcie_posedge();
    bool send_request_tlp(const uint64_t* beats, const uint8_t* keeps, size_t n_beats);
    bool wait_endpoint_idle(uint32_t max_pcie_cycles);
    uint32_t issue_mrd(uint32_t bus_addr);
    void issue_mwr(uint32_t bus_addr, uint32_t value);
    void hard_reset();
};

} // namespace SurgicalCore::HAL
