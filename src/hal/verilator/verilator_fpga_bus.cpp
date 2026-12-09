#include "verilator_fpga_bus.hpp"

#include "galvo_frame_packer.hpp"
#include "Vsc_artix7_pcie_top.h"
#include "verilated.h"

#include <algorithm>

namespace SurgicalCore::HAL {

namespace {

// PCIe TLP header field helpers (PCI Express Base Spec r2.1, 3DW headers)
constexpr uint32_t kFmt3dwNoData   = 0x0U;   // MRd / Cpl
constexpr uint32_t kFmt3dwWithData = 0x2U;   // MWr / CplD
constexpr uint32_t kTypeMem        = 0x00U;
constexpr uint32_t kTypeCpl        = 0x0AU;
constexpr uint32_t kCplStatusSC    = 0x0U;
constexpr uint32_t kCplStatusUR    = 0x1U;

constexpr uint32_t make_dw0(uint32_t fmt, uint32_t type, uint32_t length_dw) noexcept {
    return ((fmt & 0x3U) << 29) | ((type & 0x1FU) << 24) | (length_dw & 0x3FFU);
}

constexpr uint32_t make_req_dw1(uint16_t requester_id, uint8_t tag, uint8_t first_be) noexcept {
    return (static_cast<uint32_t>(requester_id) << 16) | (static_cast<uint32_t>(tag) << 8) | (first_be & 0x0FU);
}

constexpr uint32_t kTlpGuardPcieCycles = 4096U;

} // namespace

VerilatorFPGABus::VerilatorFPGABus()
    : top_(std::make_unique<Vsc_artix7_pcie_top>())
{
    hard_reset();
}

VerilatorFPGABus::~VerilatorFPGABus() {
    if (top_) {
        top_->final();
    }
}

void VerilatorFPGABus::hard_reset() {
    top_->sys_clk_100m_p      = 0;
    top_->sys_clk_100m_n      = 1;
    top_->pcie_refclk_100m_p  = 0;
    top_->pcie_refclk_100m_n  = 1;
    top_->sim_pcie_user_clk_i = 0;
    top_->pcie_perst_n        = 0;
    top_->pcie_rx_p           = 0x0;
    top_->pcie_rx_n           = 0xF;

    top_->sim_rc_req_tdata  = 0;
    top_->sim_rc_req_tkeep  = 0;
    top_->sim_rc_req_tlast  = 0;
    top_->sim_rc_req_tvalid = 0;
    top_->sim_rc_cpl_tready = 1;   // Root Complex always sinks completions

    top_->estop_closed_ok_i       = 1;
    top_->brake_locked_ok_i       = 1;
    top_->fiber_ok_i              = 1;
    top_->foot_pedal_i            = 0;
    top_->shutter_closed_sensor_i = 1;
    top_->ecg_rwave_ok_i          = 1;
    top_->xy2_status_rx_p         = 0;
    top_->xy2_status_rx_n         = 1;
    top_->eval();

    // PERST# asserted for 16 sys_clk cycles, then released -> pcie_7x_0 reset + link training
    step_cycles(16);
    top_->pcie_perst_n = 1;

    for (uint32_t guard = 0; guard < 20'000U && top_->sim_lnksta_cls_o == 0U; ++guard) {
        step_cycles(1);
    }
    // Allow the 2-FF sys_clk reset synchronizer and DNA_PORT reader to settle
    step_cycles(16);
}

void VerilatorFPGABus::apply_feedback_pins() noexcept {
    // Slotted optosensor model: blade closed whenever the 24V coil is de-energized (unless jammed)
    top_->shutter_closed_sensor_i = simulated_shutter_stuck_ ? 0 : (top_->shutter_24v_en_o ? 0 : 1);
}

void VerilatorFPGABus::advance_one_edge() {
    const uint64_t t = std::min(next_sys_edge_ps_, next_pcie_edge_ps_);
    const bool sys_edge  = (next_sys_edge_ps_ == t);
    const bool pcie_edge = (next_pcie_edge_ps_ == t);
    time_ps_ = t;

    if (sys_edge) {
        sys_clk_level_ = !sys_clk_level_;
        next_sys_edge_ps_ += kSysHalfPs;
    }
    if (pcie_edge) {
        pcie_clk_level_ = !pcie_clk_level_;
        next_pcie_edge_ps_ += kPcieHalfPs;
    }

    apply_feedback_pins();
    top_->sys_clk_100m_p      = sys_clk_level_ ? 1 : 0;
    top_->sys_clk_100m_n      = sys_clk_level_ ? 0 : 1;
    top_->pcie_refclk_100m_p  = sys_clk_level_ ? 1 : 0;   // 100 MHz HCSL REFCLK
    top_->pcie_refclk_100m_n  = sys_clk_level_ ? 0 : 1;
    top_->sim_pcie_user_clk_i = pcie_clk_level_ ? 1 : 0;  // 125 MHz user_clk_out
    top_->eval();

    if (sys_edge && sys_clk_level_) {
        ++cycle_count_;
        const uint32_t strobes = top_->sim_phy_dispatch_o;
        if (strobes != 0U) {
            for (size_t phy = 0; phy < phy_dispatched_.size(); ++phy) {
                if ((strobes >> phy) & 0x1U) {
                    ++phy_dispatched_[phy];
                }
            }
        }
    }
    if (pcie_edge && pcie_clk_level_) {
        ++pcie_cycle_count_;
    }
}

void VerilatorFPGABus::advance_to_pcie_posedge() {
    const uint64_t target = pcie_cycle_count_ + 1U;
    while (pcie_cycle_count_ < target) {
        advance_one_edge();
    }
}

void VerilatorFPGABus::step_cycles(uint64_t cycles) {
    const uint64_t target = cycle_count_ + cycles;
    while (cycle_count_ < target) {
        advance_one_edge();
    }
}

bool VerilatorFPGABus::send_request_tlp(const uint64_t* beats, const uint8_t* keeps, size_t n_beats) {
    bool ok = true;
    for (size_t i = 0; i < n_beats && ok; ++i) {
        top_->sim_rc_req_tdata  = beats[i];
        top_->sim_rc_req_tkeep  = keeps[i];
        top_->sim_rc_req_tlast  = (i + 1U == n_beats) ? 1 : 0;
        top_->sim_rc_req_tvalid = 1;

        bool accepted = false;
        for (uint32_t guard = 0; guard < kTlpGuardPcieCycles; ++guard) {
            // tready is a function of endpoint state only; sample it ahead of the edge
            const bool ready = top_->sim_rc_req_tready != 0;
            advance_to_pcie_posedge();
            if (ready) {
                accepted = true;
                break;
            }
        }
        ok = accepted;
    }
    top_->sim_rc_req_tvalid = 0;
    top_->sim_rc_req_tlast  = 0;
    if (!ok) {
        ++stats_.timeouts;
    }
    return ok;
}

bool VerilatorFPGABus::wait_endpoint_idle(uint32_t max_pcie_cycles) {
    for (uint32_t guard = 0; guard < max_pcie_cycles; ++guard) {
        if (top_->sim_ep_idle_o) {
            return true;
        }
        advance_to_pcie_posedge();
    }
    ++stats_.timeouts;
    return false;
}

void VerilatorFPGABus::issue_mwr(uint32_t bus_addr, uint32_t value) {
    const uint32_t dw0 = make_dw0(kFmt3dwWithData, kTypeMem, 1U);
    const uint32_t dw1 = make_req_dw1(kRequesterId, next_tag_++, 0xFU);
    const uint32_t dw2 = bus_addr & ~0x3U;
    const uint64_t beats[2] = {
        (static_cast<uint64_t>(dw1) << 32) | dw0,
        (static_cast<uint64_t>(value) << 32) | dw2
    };
    const uint8_t keeps[2] = {0xFF, 0xFF};
    if (send_request_tlp(beats, keeps, 2U)) {
        ++stats_.mwr_tlps;
        // Posted write retires once the bridge has completed the CDC + AXI4-Lite write handshake
        (void)wait_endpoint_idle(kTlpGuardPcieCycles);
    }
}

uint32_t VerilatorFPGABus::issue_mrd(uint32_t bus_addr) {
    const uint8_t  tag = next_tag_++;
    const uint32_t dw0 = make_dw0(kFmt3dwNoData, kTypeMem, 1U);
    const uint32_t dw1 = make_req_dw1(kRequesterId, tag, 0xFU);
    const uint32_t dw2 = bus_addr & ~0x3U;
    const uint64_t beats[2] = {
        (static_cast<uint64_t>(dw1) << 32) | dw0,
        static_cast<uint64_t>(dw2)
    };
    const uint8_t keeps[2] = {0xFF, 0x0F};
    if (!send_request_tlp(beats, keeps, 2U)) {
        return 0xFFFF'FFFFU;
    }
    ++stats_.mrd_tlps;

    // Collect the completion TLP (64-bit AXI4-Stream, 2 beats for a 3DW header + 1 DW)
    uint64_t cpl_beat[2] = {0, 0};
    uint8_t  cpl_keep[2] = {0, 0};
    size_t   n_beats = 0;
    bool     got_last = false;
    for (uint32_t guard = 0; guard < kTlpGuardPcieCycles && !got_last; ++guard) {
        if (top_->sim_rc_cpl_tvalid && top_->sim_rc_cpl_tready) {
            if (n_beats < 2U) {
                cpl_beat[n_beats] = top_->sim_rc_cpl_tdata;
                cpl_keep[n_beats] = static_cast<uint8_t>(top_->sim_rc_cpl_tkeep);
            }
            ++n_beats;
            got_last = top_->sim_rc_cpl_tlast != 0;
        }
        advance_to_pcie_posedge();
    }
    (void)wait_endpoint_idle(kTlpGuardPcieCycles);

    if (!got_last) {
        ++stats_.timeouts;
        return 0xFFFF'FFFFU;   // Completion timeout -> master abort semantics
    }
    if (n_beats != 2U) {
        ++stats_.protocol_errors;
        return 0xFFFF'FFFFU;
    }

    const uint32_t c_dw0 = static_cast<uint32_t>(cpl_beat[0] & 0xFFFF'FFFFULL);
    const uint32_t c_dw1 = static_cast<uint32_t>(cpl_beat[0] >> 32);
    const uint32_t c_dw2 = static_cast<uint32_t>(cpl_beat[1] & 0xFFFF'FFFFULL);
    const uint32_t data  = static_cast<uint32_t>(cpl_beat[1] >> 32);

    const uint32_t fmt        = (c_dw0 >> 29) & 0x3U;
    const uint32_t type       = (c_dw0 >> 24) & 0x1FU;
    const uint32_t length_dw  = c_dw0 & 0x3FFU;
    const uint16_t cpl_id     = static_cast<uint16_t>(c_dw1 >> 16);
    const uint32_t status     = (c_dw1 >> 13) & 0x7U;
    const uint32_t byte_count = c_dw1 & 0xFFFU;
    const uint16_t req_id     = static_cast<uint16_t>(c_dw2 >> 16);
    const uint8_t  cpl_tag    = static_cast<uint8_t>((c_dw2 >> 8) & 0xFFU);
    const uint32_t lower_addr = c_dw2 & 0x7FU;

    const bool header_ids_ok = (cpl_id == kCompleterId) && (req_id == kRequesterId) && (cpl_tag == tag) &&
                               (lower_addr == (dw2 & 0x7FU));

    if (fmt == kFmt3dwNoData && type == kTypeCpl && status == kCplStatusUR && header_ids_ok) {
        ++stats_.ur_completions;
        return 0xFFFF'FFFFU;
    }
    if (fmt == kFmt3dwWithData && type == kTypeCpl && status == kCplStatusSC && length_dw == 1U &&
        byte_count == 4U && header_ids_ok && cpl_keep[0] == 0xFFU && cpl_keep[1] == 0xFFU) {
        ++stats_.cpld_tlps;
        return data;
    }
    ++stats_.protocol_errors;
    return 0xFFFF'FFFFU;
}

uint32_t VerilatorFPGABus::read_reg32(uint32_t offset) {
    return issue_mrd(kBar0Base + (offset & 0xFFCU));
}

void VerilatorFPGABus::write_reg32(uint32_t offset, uint32_t value) {
    issue_mwr(kBar0Base + (offset & 0xFFCU), value);
}

uint32_t VerilatorFPGABus::read_bus_address(uint32_t bus_addr) {
    return issue_mrd(bus_addr);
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
    status.is_cleared = (flags != 0xFFFF'FFFFU) && ((flags & 0x04U) != 0);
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
        case InterlockCause::MOTION_WATCHDOG: {
            const uint32_t limit = read_reg32(FPGARegisters::REG_MOTION_LIMIT_UM);
            const uint32_t eff_limit = (limit == 0U || limit == 0xFFFF'FFFFU) ? 100U : limit;
            write_reg32(FPGARegisters::REG_MOTION_DISPLACEMENT_UM, eff_limit + 100U);
            break;
        }
        case InterlockCause::OPTICAL_FIBER_BREAK:
            set_fiber_ok(false);
            break;
        case InterlockCause::GALVO_POSITION_ERROR:
            // GLV-01 servo driver asserts following error on the differential XY2-100 status line
            set_galvo_following_error(true);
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
        case InterlockCause::WATCHDOG_TIMEOUT:
            // Host heartbeat freeze: let the synthesized SAF-01 watchdog window elapse in RTL time
            for (uint32_t chunk = 0; chunk < 120U; ++chunk) {
                step_cycles(10'000U);
                if ((read_reg32(FPGARegisters::REG_STATUS_FLAGS) & 0x04U) == 0U) {
                    break;
                }
            }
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

void VerilatorFPGABus::set_watchdog_timeout_ms(uint32_t timeout_ms) {
    // The SAF-01 heartbeat window is synthesized into the bitstream (WATCHDOG_TIMEOUT_MS = 10 ms in
    // sc_pkg.sv); it is not host-programmable over BAR0, so the request is only recorded.
    requested_wd_ms_ = timeout_ms;
}

uint32_t VerilatorFPGABus::get_phy_frames_dispatched(uint8_t phy_id) const {
    return (phy_id < phy_dispatched_.size()) ? phy_dispatched_[phy_id] : 0U;
}

void VerilatorFPGABus::advance_hardware_time_ns(uint64_t duration_ns) {
    step_cycles((duration_ns + 9U) / 10U);   // 10 ns per 100 MHz sys_clk cycle
}

void VerilatorFPGABus::await_actuator_dispatch() {
    const uint32_t pacer_cfg = read_reg32(FPGARegisters::REG_PACER_CYCLES);
    const uint64_t cycles_per_frame = (pacer_cfg == 0U || pacer_cfg == 0xFFFF'FFFFU) ? 5'000ULL : pacer_cfg;
    uint32_t depth = read_reg32(FPGARegisters::REG_FIFO_DEPTH);
    if (depth == 0U || depth == 0xFFFF'FFFFU) {
        return;
    }
    const uint64_t budget = (static_cast<uint64_t>(depth) + 2U) * cycles_per_frame + 1'024U;
    const uint64_t poll   = std::clamp<uint64_t>(cycles_per_frame / 16U, 16U, 256U);
    const uint64_t start  = cycle_count_;
    while ((cycle_count_ - start) < budget) {
        step_cycles(poll);
        depth = read_reg32(FPGARegisters::REG_FIFO_DEPTH);
        if (depth == 0U) {
            return;
        }
        if ((read_reg32(FPGARegisters::REG_STATUS_FLAGS) & 0x04U) == 0U) {
            return;   // SAF-01 tripped: FIFO is flushed and no further frames will launch
        }
    }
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

void VerilatorFPGABus::set_galvo_following_error(bool fault) {
    top_->xy2_status_rx_p = fault ? 1 : 0;
    top_->xy2_status_rx_n = fault ? 0 : 1;
    top_->eval();
}

void VerilatorFPGABus::set_simulated_shutter_stuck(bool stuck) {
    simulated_shutter_stuck_ = stuck;
    apply_feedback_pins();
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

bool VerilatorFPGABus::is_saf01_fault_led_on() const noexcept {
    return top_->led_saf01_fault_o != 0;
}

bool VerilatorFPGABus::pcie_link_up() const noexcept {
    return top_->led_pcie_link_up_o != 0;
}

float VerilatorFPGABus::pcie_link_speed_gts() const noexcept {
    switch (top_->sim_lnksta_cls_o) {
        case 1U: return 2.5f;   // PCI_EXP_LNKSTA_CLS_2_5GB (degraded Gen1)
        case 2U: return 5.0f;   // PCI_EXP_LNKSTA_CLS_5_0GB (SC-200 REV 2.2 Gen2)
        default: return 0.0f;   // link down (Gen3 8.0 GT/s is never trained by this endpoint)
    }
}

uint32_t VerilatorFPGABus::pcie_link_width() const noexcept {
    return top_->sim_lnksta_nlw_o;
}

uint32_t VerilatorFPGABus::pcie_msi_count() const noexcept {
    return top_->sim_msi_count_o;
}

} // namespace SurgicalCore::HAL
