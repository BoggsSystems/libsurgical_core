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

    fpga.feed_watchdog(1);
    fpga.set_foot_pedal(true);
    fpga.write_reg32(FPGARegisters::REG_SYSTEM_CONTROL, 0x3U);
    assert(fpga.is_shutter_24v_enabled());
    assert(fpga.submit_galvo_command(cmd));
    assert(fpga.get_galvo_queue_depth() == 3U);

    fpga.trip_interlock(InterlockCause::MOTION_WATCHDOG);
    assert(!fpga.is_laser_gate_active());
    assert(!fpga.is_shutter_24v_enabled());
    assert(fpga.get_interlock_status().active_fault == InterlockCause::MOTION_WATCHDOG);
#endif

    std::cout << "[PASS] test_galvo_frame_packer\n";
    return 0;
}
