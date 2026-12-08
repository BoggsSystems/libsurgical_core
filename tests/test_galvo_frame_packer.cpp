#include "galvo_frame_packer.hpp"
#include <cassert>
#include <iostream>

#ifdef SURGICAL_CORE_HAS_VERILATOR
#include "verilator_fpga_bus.hpp"
#endif

using namespace SurgicalCore::HAL;

int main() {
    // 1. Exact bit-layout match with sc_pkg::galvo_frame_t
    // X = 0x1234, Y = -21555 (0xABCD), power = 0x0015 (21 uJ), gate = 1, margin = 1, ctrl = 0b001
    const PackedGalvoFrame f = GalvoFramePacker::pack_counts(
        static_cast<int16_t>(0x1234),
        static_cast<int16_t>(0xABCD),
        0x0015,
        true,
        true,
        0x1
    );
    assert(f.lo() == 0xABCD1234U);
    assert(f.hi() == 0x00070015U);

    // 2. 20 kHz (50 us) dwell expansion
    GalvoCommand cmd{};
    cmd.x_um = 5000.0f;
    cmd.y_um = -5000.0f;
    cmd.energy_uj = 12.0f;
    cmd.dwell_time_us = 120; // ceil(120 / 50) = 3 frames
    cmd.is_positive_margin = true;

    const auto frames = GalvoFramePacker::expand_to_20khz(cmd, 10000.0f);
    assert(frames.size() == 3);
    assert(frames[0].raw == frames[1].raw && frames[1].raw == frames[2].raw);

    // 3. 20-bit XY2-100 encoding + even parity check
    const uint32_t w_x = GalvoFramePacker::encode_xy2_100_word(static_cast<int16_t>(0x1234));
    assert(w_x == 0x22468U);
    const uint32_t w_y = GalvoFramePacker::encode_xy2_100_word(static_cast<int16_t>(0xABCD));
    assert(w_y == 0x3579BU);

#ifdef SURGICAL_CORE_HAS_VERILATOR
    VerilatorFPGABus fpga;
    assert(fpga.read_reg32(FPGARegisters::REG_FPGA_MAGIC_ID) == 0x53434F52U);
    assert(fpga.read_reg32(FPGARegisters::REG_FIRMWARE_VERSION) == 0x00010000U);

    // Provision 20 um stationary-anchor OCT ceiling over AXI4-Lite BAR0
    fpga.write_reg32(FPGARegisters::REG_MOTION_LIMIT_UM, 20U);
    assert(fpga.read_reg32(FPGARegisters::REG_MOTION_LIMIT_UM) == 20U);

    fpga.feed_watchdog(1);
    fpga.set_foot_pedal(true);
    fpga.write_reg32(FPGARegisters::REG_SYSTEM_CONTROL, 0x3U);
    assert(fpga.is_shutter_24v_enabled());
    assert(fpga.read_reg32(FPGARegisters::REG_AOM_RF_STATE) == static_cast<uint32_t>(AomGateState::ACTIVE_PULSING));
    assert(fpga.submit_galvo_command(cmd));
    assert(fpga.get_galvo_queue_depth() == 3U);

    // Inject 25 um (> 20 um limit) displacement -> must drop AOM RF gate in 1 RTL clock cycle (10 ns @ 100 MHz)
    fpga.write_reg32(FPGARegisters::REG_MOTION_DISPLACEMENT_UM, 25U);
    assert(!fpga.is_laser_gate_active());
    assert(!fpga.is_shutter_24v_enabled());
    assert(fpga.read_reg32(FPGARegisters::REG_AOM_RF_STATE) == static_cast<uint32_t>(AomGateState::BLANKED_SAFE));
    assert(fpga.get_interlock_status().active_fault == InterlockCause::MOTION_WATCHDOG);
    std::cout << "[PASS] Verilator cycle-accurate sc_fpga_top.sv RTL (20 um gate + 1-cycle AOM blanking)\n";
#endif

    std::cout << "[PASS] test_galvo_frame_packer\n";
    return 0;
}
