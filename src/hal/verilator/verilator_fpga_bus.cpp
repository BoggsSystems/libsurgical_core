#include "verilator_fpga_bus.hpp"
#include "galvo_frame_packer.hpp"
#include "Vsc_fpga_top.h"
#include "verilated.h"

namespace SurgicalCore::HAL {

VerilatorFPGABus::VerilatorFPGABus()
    : top_(std::make_unique<Vsc_fpga_top>())
{
    top_->clk = 0;
    top_->rst_n = 0;
    top_->s_axi_awaddr = 0;
    top_->s_axi_awvalid = 0;
    top_->s_axi_wdata = 0;
    top_->s_axi_wstrb = 0xF;
    top_->s_axi_wvalid = 0;
    top_->s_axi_bready = 0;
    top_->s_axi_araddr = 0;
    top_->s_axi_arvalid = 0;
    top_->s_axi_rready = 0;

    top_->estop_closed_ok_i = 1;
    top_->brake_locked_ok_i = 1;
    top_->fiber_ok_i = 1;
    top_->foot_pedal_i = 0;
    top_->shutter_closed_sensor_i = 1;
    top_->xy2_status_rx_i = 0;
    top_->ecg_rwave_ok_i = 1;

    step_cycles(10);
    top_->rst_n = 1;
    step_cycles(2);
}

VerilatorFPGABus::~VerilatorFPGABus() = default;

void VerilatorFPGABus::tick_posedge_negedge() {
    top_->shutter_closed_sensor_i = simulated_shutter_stuck_ ? 0 : (top_->shutter_24v_en_o ? 0 : 1);
    top_->clk = 1;
    top_->eval();
    top_->shutter_closed_sensor_i = simulated_shutter_stuck_ ? 0 : (top_->shutter_24v_en_o ? 0 : 1);
    top_->clk = 0;
    top_->eval();
    ++cycle_count_;
}

void VerilatorFPGABus::step_cycles(uint64_t cycles) {
    for (uint64_t i = 0; i < cycles; ++i) {
        tick_posedge_negedge();
    }
}

uint32_t VerilatorFPGABus::read_reg32(uint32_t offset) {
    top_->s_axi_araddr = static_cast<uint16_t>(offset & 0x0FFFU);
    top_->s_axi_arvalid = 1;
    top_->s_axi_rready = 1;

    for (int guard = 0; guard < 16; ++guard) {
        tick_posedge_negedge();
        if (top_->s_axi_arready) {
            top_->s_axi_arvalid = 0;
        }
        if (top_->s_axi_rvalid) {
            const uint32_t data = top_->s_axi_rdata;
            top_->s_axi_rready = 0;
            tick_posedge_negedge();
            return data;
        }
    }

    top_->s_axi_arvalid = 0;
    top_->s_axi_rready = 0;
    return 0xFFFFFFFFU;
}

void VerilatorFPGABus::write_reg32(uint32_t offset, uint32_t value) {
    top_->s_axi_awaddr = static_cast<uint16_t>(offset & 0x0FFFU);
    top_->s_axi_awvalid = 1;
    top_->s_axi_wdata = value;
    top_->s_axi_wstrb = 0xF;
    top_->s_axi_wvalid = 1;
    top_->s_axi_bready = 1;

    for (int guard = 0; guard < 16; ++guard) {
        tick_posedge_negedge();
        if (top_->s_axi_awready) {
            top_->s_axi_awvalid = 0;
        }
        if (top_->s_axi_wready) {
            top_->s_axi_wvalid = 0;
        }
        if (top_->s_axi_bvalid) {
            top_->s_axi_bready = 0;
            tick_posedge_negedge();
            return;
        }
    }

    top_->s_axi_awvalid = 0;
    top_->s_axi_wvalid = 0;
    top_->s_axi_bready = 0;
}

bool VerilatorFPGABus::submit_galvo_command(const GalvoCommand& cmd) {
    const auto status = get_interlock_status();
    if (!status.is_cleared) {
        return false;
    }

    const auto frames = GalvoFramePacker::expand_to_20khz(cmd);
    for (const auto& frame : frames) {
        if (get_galvo_queue_depth() >= 1024U) {
            return false;
        }
        write_reg32(FPGARegisters::REG_FIFO_PUSH_LO, frame.lo());
        write_reg32(FPGARegisters::REG_FIFO_PUSH_HI, frame.hi());
    }
    return true;
}

uint32_t VerilatorFPGABus::get_galvo_queue_depth() const {
    return const_cast<VerilatorFPGABus*>(this)->read_reg32(FPGARegisters::REG_FIFO_DEPTH);
}

void VerilatorFPGABus::flush_galvo_queue() {
    write_reg32(FPGARegisters::REG_FIFO_CTRL, 0x1U);
}

CraterTelemetry VerilatorFPGABus::get_crater_telemetry() {
    CraterTelemetry t{};
    t.crater_depth_um = read_reg32(FPGARegisters::REG_CRATER_DEPTH_UM);
    t.energy_delivered_uj = read_reg32(FPGARegisters::REG_ENERGY_DELIVERED_UJ);
    t.vaporized_voxels = read_reg32(FPGARegisters::REG_VAPORIZED_VOXELS);
    t.executed_commands = read_reg32(FPGARegisters::REG_GALVO_QUEUE_TAIL);
    t.queue_depth = get_galvo_queue_depth();
    return t;
}

void VerilatorFPGABus::feed_watchdog(uint64_t timestamp_ns) {
    write_reg32(FPGARegisters::REG_WATCHDOG_HEARTBEAT, static_cast<uint32_t>(timestamp_ns & 0xFFFFFFFFULL));
}

InterlockStatus VerilatorFPGABus::get_interlock_status() {
    InterlockStatus status{};
    const uint32_t flags = read_reg32(FPGARegisters::REG_STATUS_FLAGS);
    status.is_cleared = (flags & 0x04U) != 0;
    status.aom_state = static_cast<AomGateState>(read_reg32(FPGARegisters::REG_AOM_RF_STATE));
    status.shutter_state = static_cast<ShutterState>(read_reg32(FPGARegisters::REG_SHUTTER_STATE));
    status.active_fault = static_cast<InterlockCause>(read_reg32(FPGARegisters::REG_INTERLOCK_CAUSE));
    status.queue_pending_commands = get_galvo_queue_depth();
    return status;
}

void VerilatorFPGABus::trip_interlock(InterlockCause cause) {
    switch (cause) {
        case InterlockCause::E_STOP_BUTTON:
            set_estop_ok(false);
            break;
        case InterlockCause::MOTION_WATCHDOG:
            write_reg32(FPGARegisters::REG_MOTION_DISPLACEMENT_UM, 200U);
            break;
        case InterlockCause::OPTICAL_FIBER_BREAK:
            set_fiber_ok(false);
            break;
        case InterlockCause::FOOT_PEDAL_RELEASE:
            set_foot_pedal(false);
            break;
        case InterlockCause::SDF_FLOOR_BREACH:
            write_reg32(FPGARegisters::REG_SAFETY_FLOOR_UM, 500U);
            write_reg32(FPGARegisters::REG_MIN_SDF_UM, 100U);
            break;
        case InterlockCause::ECG_WINDOW_VETO:
            set_ecg_rwave_window_ok(false);
            break;
        case InterlockCause::SHUTTER_STUCK_OPEN:
            set_simulated_shutter_stuck(true);
            write_reg32(FPGARegisters::REG_SYSTEM_CONTROL, 0U);
            step_cycles(600005);
            break;
        default:
            write_reg32(FPGARegisters::REG_SYSTEM_CONTROL, 0U);
            break;
    }
    step_cycles(1);
}

bool VerilatorFPGABus::reset_interlock() {
    write_reg32(FPGARegisters::REG_MOTION_DISPLACEMENT_UM, 0U);
    feed_watchdog(cycle_count_);
    const uint32_t ctrl = read_reg32(FPGARegisters::REG_SYSTEM_CONTROL);
    write_reg32(FPGARegisters::REG_SYSTEM_CONTROL, ctrl | 0x04U);
    return get_interlock_status().is_cleared;
}

void VerilatorFPGABus::set_estop_ok(bool closed_ok) {
    top_->estop_closed_ok_i = closed_ok ? 1 : 0;
    top_->eval();
}

void VerilatorFPGABus::set_brake_locked_ok(bool locked_ok) {
    top_->brake_locked_ok_i = locked_ok ? 1 : 0;
    top_->eval();
}

void VerilatorFPGABus::set_fiber_ok(bool intact) {
    top_->fiber_ok_i = intact ? 1 : 0;
    top_->eval();
}

void VerilatorFPGABus::set_foot_pedal(bool pressed) {
    top_->foot_pedal_i = pressed ? 1 : 0;
    top_->eval();
}

void VerilatorFPGABus::set_simulated_shutter_stuck(bool stuck) {
    simulated_shutter_stuck_ = stuck;
    top_->shutter_closed_sensor_i = simulated_shutter_stuck_ ? 0 : (top_->shutter_24v_en_o ? 0 : 1);
    top_->eval();
}

void VerilatorFPGABus::set_ecg_rwave_window_ok(bool ok) {
    top_->ecg_rwave_ok_i = ok ? 1 : 0;
    top_->eval();
}

bool VerilatorFPGABus::get_ecg_rwave_window_ok() const {
    return top_->ecg_rwave_ok_i != 0;
}

bool VerilatorFPGABus::is_laser_gate_active() const noexcept {
    return top_->laser_gate_o != 0;
}

bool VerilatorFPGABus::is_shutter_24v_enabled() const noexcept {
    return top_->shutter_24v_en_o != 0;
}

} // namespace SurgicalCore::HAL
