#pragma once

#include "fpga_bus_interface.hpp"
#include <cstdint>
#include <memory>

class Vsc_fpga_top;

namespace SurgicalCore::HAL {

/**
 * @brief Cycle-accurate IFPGABus implementation backed by Verilator-compiled SystemVerilog.
 *
 * Drives `sc_fpga_top` via its AXI4-Lite BAR0 slave and physical safety pins,
 * allowing host C++ planning and safety code to verify the exact FPGA RTL on macOS/Linux.
 */
class VerilatorFPGABus : public IFPGABus {
public:
    VerilatorFPGABus();
    ~VerilatorFPGABus() override;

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

    // Deterministic simulation controls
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

private:
    std::unique_ptr<Vsc_fpga_top> top_;
    mutable uint64_t cycle_count_{0};
    bool simulated_shutter_stuck_{false};

    void tick_posedge_negedge();
};

} // namespace SurgicalCore::HAL
