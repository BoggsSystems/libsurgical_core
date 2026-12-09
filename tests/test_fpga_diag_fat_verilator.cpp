// Standalone Verilator test for the Stage-8A factory diagnostic bitstream
// top (hardware/rtl/sc_fpga_diag_fat.sv). No gtest dependency.
//
// Build & run:
//   verilator --cc --exe --build -j 8 -Wno-fatal --top-module sc_fpga_diag_fat \
//       -CFLAGS -std=c++20 hardware/rtl/sc_pkg.sv hardware/rtl/sc_fpga_diag_fat.sv \
//       tests/test_fpga_diag_fat_verilator.cpp -Mdir /tmp/diag_obj
//   /tmp/diag_obj/Vsc_fpga_diag_fat
//
// Returns 0 when every check passes, 1 otherwise.

#include "Vsc_fpga_diag_fat.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

namespace {

// BAR0 offsets (see sc_fpga_diag_fat.sv header)
constexpr uint32_t kRegMagic        = 0x000;
constexpr uint32_t kRegVersion      = 0x004;
constexpr uint32_t kRegSysCtl       = 0x008;
constexpr uint32_t kRegStatus       = 0x00C;
constexpr uint32_t kRegShutterLatch = 0x010;
constexpr uint32_t kRegCause        = 0x018;
constexpr uint32_t kRegEstopLatch   = 0x028;
constexpr uint32_t kRegPhyMask      = 0x084;
constexpr uint32_t kRegFaultDelta   = 0x088;
constexpr uint32_t kRegDnaLo        = 0x08C;
constexpr uint32_t kRegDnaHi        = 0x090;
constexpr uint32_t kRegCrcCtl       = 0x094;
constexpr uint32_t kRegCrcPush      = 0x098;
constexpr uint32_t kRegCrcResult    = 0x09C;
constexpr uint32_t kRegFrameCount   = 0x0A0;
constexpr uint32_t kRegLbStatus     = 0x0A4;
constexpr uint32_t kRegPacerTicks   = 0x0A8;
constexpr uint32_t kRegPacerPeriod  = 0x0AC;

constexpr uint32_t kPacerCycles       = 5000;     // PACER_CYCLES_P default
constexpr uint64_t kShutterGraceCycles = 600000;  // SHUTTER_GRACE_P default (6 ms)

int g_checks = 0;
int g_failures = 0;

void check(bool cond, const char* what) {
    ++g_checks;
    if (!cond) {
        ++g_failures;
        std::printf("FAIL [%d] %s\n", g_checks, what);
    }
}

void check_eq(uint32_t got, uint32_t exp, const char* what) {
    ++g_checks;
    if (got != exp) {
        ++g_failures;
        std::printf("FAIL [%d] %s: got 0x%08X expected 0x%08X\n", g_checks, what, got, exp);
    }
}

// IEEE 802.3 reflected CRC-32 (zlib-compatible), bitwise reference.
uint32_t crc32_ref(const std::vector<uint32_t>& words) {
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t w : words) {
        for (int b = 0; b < 4; ++b) {                 // little-endian byte stream
            c ^= (w >> (8 * b)) & 0xFFu;
            for (int i = 0; i < 8; ++i) {
                c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
            }
        }
    }
    return c ^ 0xFFFFFFFFu;
}

class DiagHarness {
public:
    DiagHarness() : ctx_(std::make_unique<VerilatedContext>()),
                    top_(std::make_unique<Vsc_fpga_diag_fat>(ctx_.get())) {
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
        top_->fault_inject_i = 0;
        apply_board();
        top_->eval();
        step_cycles(4);
        top_->rst_n = 1;
        top_->eval();
        step_cycles(20);
    }

    ~DiagHarness() { top_->final(); }

    Vsc_fpga_diag_fat* top() { return top_.get(); }
    uint64_t cycles() const { return cycle_count_; }

    bool shutter_stuck = false;
    uint8_t lb_break_mask = 0;          // groups whose rx is stuck at 0
    std::vector<uint64_t> pacer_ticks;  // cycle index of each pacer tick rising edge

    // Board model: loopback wiring and a shutter that closes when de-energised.
    void apply_board() {
        top_->shutter_closed_sensor_i = shutter_stuck ? 0 : (top_->shutter_24v_en_o ? 0 : 1);
        top_->phy_lb_rx_i = static_cast<uint8_t>(top_->phy_lb_tx_o & ~lb_break_mask & 0x3F);
    }

    void tick_posedge_negedge() {
        apply_board();
        top_->clk = 1;
        top_->eval();
        ++cycle_count_;
        if (top_->pacer_tick_o && !prev_pacer_) pacer_ticks.push_back(cycle_count_);
        prev_pacer_ = top_->pacer_tick_o;
        apply_board();
        top_->clk = 0;
        top_->eval();
    }

    void step_cycles(uint64_t n) {
        for (uint64_t i = 0; i < n; ++i) tick_posedge_negedge();
    }

    // Same loop/guard structure as src/hal/verilator/verilator_fpga_bus.cpp;
    // handshakes are sampled on the stable pre-edge values so each transfer
    // completes exactly once and the master leaves every VALID deasserted.
    bool write_reg32(uint32_t offset, uint32_t value) {
        top_->s_axi_awaddr = static_cast<uint16_t>(offset & 0x0FFFu);
        top_->s_axi_awvalid = 1;
        top_->s_axi_wdata = value;
        top_->s_axi_wstrb = 0xF;
        top_->s_axi_wvalid = 1;
        top_->s_axi_bready = 1;
        top_->eval();
        for (int guard = 0; guard < 32; ++guard) {
            const bool aw_hs = top_->s_axi_awvalid && top_->s_axi_awready;
            const bool w_hs = top_->s_axi_wvalid && top_->s_axi_wready;
            const bool b_hs = top_->s_axi_bvalid && top_->s_axi_bready;
            const bool bresp_ok = top_->s_axi_bresp == 0;
            tick_posedge_negedge();
            if (aw_hs) top_->s_axi_awvalid = 0;
            if (w_hs) top_->s_axi_wvalid = 0;
            if (b_hs) {
                top_->s_axi_bready = 0;
                top_->eval();
                return bresp_ok;
            }
        }
        top_->s_axi_awvalid = 0;
        top_->s_axi_wvalid = 0;
        top_->s_axi_bready = 0;
        top_->eval();
        std::printf("FAIL write timeout @0x%03X\n", offset);
        ++g_failures;
        return false;
    }

    uint32_t read_reg32(uint32_t offset) {
        top_->s_axi_araddr = static_cast<uint16_t>(offset & 0x0FFFu);
        top_->s_axi_arvalid = 1;
        top_->s_axi_rready = 1;
        top_->eval();
        for (int guard = 0; guard < 32; ++guard) {
            const bool ar_hs = top_->s_axi_arvalid && top_->s_axi_arready;
            const bool r_hs = top_->s_axi_rvalid && top_->s_axi_rready;
            const uint32_t data = top_->s_axi_rdata;
            tick_posedge_negedge();
            if (ar_hs) top_->s_axi_arvalid = 0;
            if (r_hs) {
                top_->s_axi_rready = 0;
                top_->eval();
                return data;
            }
        }
        top_->s_axi_arvalid = 0;
        top_->s_axi_rready = 0;
        top_->eval();
        std::printf("FAIL read timeout @0x%03X\n", offset);
        ++g_failures;
        return 0xFFFFFFFFu;
    }

    bool outputs_off() const {
        return top_->actuation_en_o == 0 && top_->shutter_24v_en_o == 0;
    }

    // Edges from a fault stimulus (applied between edges) until all
    // actuation outputs read low.
    int count_cutoff_edges() {
        int edges = 0;
        while (!outputs_off() && edges < 64) {
            tick_posedge_negedge();
            ++edges;
        }
        return edges;
    }

private:
    std::unique_ptr<VerilatedContext> ctx_;
    std::unique_ptr<Vsc_fpga_diag_fat> top_;
    uint64_t cycle_count_ = 0;
    bool prev_pacer_ = false;
};

void test_identity_and_dna(DiagHarness& h) {
    check_eq(h.read_reg32(kRegMagic), 0x53434F52u, "magic");
    check_eq(h.read_reg32(kRegVersion), 0x8A010000u, "diag version");
    check_eq(h.read_reg32(0x3F0), 0xDEADBEEFu, "unmapped address reads 0xDEADBEEF");
    check_eq(h.read_reg32(kRegPacerPeriod), kPacerCycles, "pacer period register");
    check(h.outputs_off(), "actuation off after reset");
    check(!h.top()->saf01_fault_latched_o, "SAF-01 not latched after reset");
    check_eq(h.read_reg32(kRegDnaLo), 0xD5E6F789u, "DNA_LO");
    check_eq(h.read_reg32(kRegDnaHi), 0x81A2B3C4u, "DNA_HI");
}

void run_crc_frame(DiagHarness& h, const std::vector<uint32_t>& words, const char* name) {
    const uint32_t frames_before = h.read_reg32(kRegFrameCount);
    h.write_reg32(kRegCrcCtl, (static_cast<uint32_t>(words.size()) << 16) | 1u);
    check_eq(h.read_reg32(kRegCrcResult), 0u, "CRC result after seed");
    for (uint32_t w : words) h.write_reg32(kRegCrcPush, w);
    const uint32_t ctl = h.read_reg32(kRegCrcCtl);
    check_eq(ctl & 0xFFFFu, static_cast<uint32_t>(words.size()), "CRC words pushed");
    check((ctl >> 16) & 1u, "CRC done bit");
    char msg[96];
    std::snprintf(msg, sizeof(msg), "CRC-32 %s", name);
    check_eq(h.read_reg32(kRegCrcResult), crc32_ref(words), msg);
    check_eq(h.read_reg32(kRegFrameCount), frames_before + 1u, "frame counter +1");
}

void test_crc(DiagHarness& h) {
    const std::vector<uint32_t> abcdefghijklmnop = {0x64636261u, 0x68676665u, 0x6C6B6A69u, 0x706F6E6Du};
    check_eq(crc32_ref(abcdefghijklmnop), 0x943AC093u, "C++ reference CRC matches zlib");
    run_crc_frame(h, abcdefghijklmnop, "abcdefghijklmnop");
    check_eq(h.read_reg32(kRegCrcResult), 0x943AC093u, "CRC-32 abcdefghijklmnop == zlib 0x943AC093");

    std::vector<uint32_t> prbs;
    uint32_t s = 0x12345678u;
    for (int i = 0; i < 64; ++i) {
        s = s * 1664525u + 1013904223u;
        prbs.push_back(s);
    }
    run_crc_frame(h, prbs, "64-word LCG frame");

    // Pushing past the expected count must not count another frame.
    const uint32_t frames = h.read_reg32(kRegFrameCount);
    h.write_reg32(kRegCrcPush, 0xA5A5A5A5u);
    check_eq(h.read_reg32(kRegFrameCount), frames, "extra push does not count a frame");
    check_eq(frames, 2u, "two frames completed");
}

void test_pacer(DiagHarness& h) {
    const uint32_t t0 = h.read_reg32(kRegPacerTicks);
    h.pacer_ticks.clear();
    h.step_cycles(kPacerCycles * 4 + 10);
    check(h.pacer_ticks.size() >= 4, "observed >= 4 pacer ticks");
    bool exact = h.pacer_ticks.size() >= 2;
    for (size_t i = 1; i < h.pacer_ticks.size(); ++i) {
        if (h.pacer_ticks[i] - h.pacer_ticks[i - 1] != kPacerCycles) exact = false;
    }
    check(exact, "pacer period exactly 5000 cycles (20.000 kHz @ 100 MHz)");
    const uint32_t t1 = h.read_reg32(kRegPacerTicks);
    check(t1 - t0 >= 4 && t1 - t0 <= 5, "pacer tick counter register advances");
}

void test_loopback(DiagHarness& h) {
    h.write_reg32(kRegPhyMask, 0x3F);
    check_eq(h.read_reg32(kRegPhyMask), 0x3Fu, "PHY mask readback");
    int toggles[6] = {0, 0, 0, 0, 0, 0};
    uint8_t prev = h.top()->phy_lb_tx_o;
    for (int i = 0; i < 300; ++i) {
        h.tick_posedge_negedge();
        const uint8_t now = h.top()->phy_lb_tx_o;
        for (int g = 0; g < 6; ++g) {
            if (((now ^ prev) >> g) & 1u) ++toggles[g];
        }
        prev = now;
    }
    bool all_toggle = true;
    for (int t : toggles) all_toggle = all_toggle && (t > 20);
    check(all_toggle, "every PHY group tx toggles");
    uint32_t lb = h.read_reg32(kRegLbStatus);
    check_eq(lb & 0x3F3Fu, 0x003Fu, "loopback all PASS");
    check((lb >> 16) >= 256u, "loopback sample count >= 256");

    h.lb_break_mask = 0x08;                  // group 3 rx stuck at 0
    h.write_reg32(kRegLbStatus, 0x3F00u);    // W1C + restart
    h.step_cycles(300);
    lb = h.read_reg32(kRegLbStatus);
    check_eq(lb & 0x3F3Fu, 0x0837u, "loopback group 3 mismatch, others PASS");

    h.write_reg32(kRegPhyMask, 0x37);
    h.step_cycles(300);
    lb = h.read_reg32(kRegLbStatus);
    check_eq(lb & 0x3F3Fu, 0x0037u, "loopback group 3 masked out");
    check(((h.top()->phy_lb_tx_o >> 3) & 1u) == 0, "disabled group tx held low");

    h.lb_break_mask = 0;
    h.write_reg32(kRegPhyMask, 0x3F);
    h.step_cycles(300);
    lb = h.read_reg32(kRegLbStatus);
    check_eq(lb & 0x3F3Fu, 0x003Fu, "loopback restored all PASS");
}

void test_saf01_inject(DiagHarness& h) {
    auto* t = h.top();
    h.write_reg32(kRegSysCtl, 0x1);
    h.step_cycles(3);
    check(t->actuation_en_o == 0x3F && t->shutter_24v_en_o, "armed: actuation + shutter enabled");
    t->fault_inject_i = 1;
    const int edges = h.count_cutoff_edges();
    std::printf("INFO fault_inject pin->cutoff edges = %d\n", edges);
    check(edges >= 1 && edges <= 2, "fault_inject cutoff within 2 clk edges (< 2 us)");
    check(t->saf01_fault_latched_o, "SAF-01 latched");
    h.step_cycles(3);
    const uint32_t delta = h.read_reg32(kRegFaultDelta);
    std::printf("INFO FAULT_CLK_DELTA = %u\n", delta);
    check(delta >= 1 && delta <= 2, "FAULT_CLK_DELTA in 1..2");
    check_eq(h.read_reg32(kRegCause), 0xFu, "cause = generic fault inject");
    check_eq(h.read_reg32(kRegSysCtl), 0u, "arm auto-cleared");
    h.write_reg32(kRegSysCtl, 0x1);
    h.step_cycles(3);
    check(h.outputs_off(), "re-arm blocked while latched");
    h.write_reg32(kRegSysCtl, 0x4);
    h.step_cycles(3);
    check(t->saf01_fault_latched_o, "reset refused while fault pin asserted");
    t->fault_inject_i = 0;
    h.step_cycles(3);
    h.write_reg32(kRegSysCtl, 0x4);
    h.step_cycles(2);
    check(!t->saf01_fault_latched_o, "reset accepted once healthy");
    h.write_reg32(kRegSysCtl, 0x1);
    h.step_cycles(3);
    check(t->actuation_en_o == 0x3F && t->shutter_24v_en_o, "re-armed after reset");
    h.write_reg32(kRegSysCtl, 0x0);
    h.step_cycles(1000);
    check(!t->saf01_fault_latched_o && h.outputs_off(), "healthy disarm does not trip");
}

void test_estop(DiagHarness& h) {
    auto* t = h.top();
    h.write_reg32(kRegPhyMask, 0x15);
    h.write_reg32(kRegSysCtl, 0x1);
    h.step_cycles(3);
    check(t->actuation_en_o == 0x15 && t->shutter_24v_en_o, "actuation follows PHY mask");
    t->estop_closed_ok_i = 0;
    const int edges = h.count_cutoff_edges();
    check(edges >= 1 && edges <= 2, "E-Stop cutoff within 2 clk edges");
    h.step_cycles(3);
    const uint32_t delta = h.read_reg32(kRegFaultDelta);
    check(delta >= 1 && delta <= 2, "FAULT_CLK_DELTA (E-Stop) in 1..2");
    check_eq(h.read_reg32(kRegEstopLatch), 1u, "E-Stop latch set");
    check_eq(h.read_reg32(kRegCause), 1u, "cause = E-Stop");
    h.write_reg32(kRegEstopLatch, 1u);
    check_eq(h.read_reg32(kRegEstopLatch), 1u, "E-Stop W1C refused while loop open");
    h.write_reg32(kRegSysCtl, 0x4);
    h.step_cycles(2);
    check(t->saf01_fault_latched_o, "SAF-01 reset refused while E-Stop open");
    t->estop_closed_ok_i = 1;
    h.step_cycles(3);
    check_eq(h.read_reg32(kRegEstopLatch), 1u, "E-Stop latch sticky after release");
    h.write_reg32(kRegEstopLatch, 1u);
    check_eq(h.read_reg32(kRegEstopLatch), 0u, "E-Stop W1C clears after release");
    h.write_reg32(kRegSysCtl, 0x4);
    h.step_cycles(2);
    check(!t->saf01_fault_latched_o, "SAF-01 cleared after E-Stop release");
    h.write_reg32(kRegPhyMask, 0x3F);
}

void test_shutter(DiagHarness& h) {
    auto* t = h.top();
    h.write_reg32(kRegSysCtl, 0x1);
    h.step_cycles(3);
    check(t->shutter_24v_en_o, "armed for shutter test");
    h.shutter_stuck = true;
    h.step_cycles(1000);
    check(!t->saf01_fault_latched_o, "open sensor while energised is not a fault");
    h.write_reg32(kRegSysCtl, 0x0);
    h.step_cycles(kShutterGraceCycles - 1000);
    check(!t->saf01_fault_latched_o, "no shutter fault inside the 6 ms transit grace");
    h.step_cycles(1100);
    check(t->saf01_fault_latched_o, "shutter stuck-open latches SAF-01 after grace");
    check_eq(h.read_reg32(kRegShutterLatch), 1u, "shutter latch set");
    check_eq(h.read_reg32(kRegCause), 7u, "cause = shutter stuck open");
    h.write_reg32(kRegShutterLatch, 1u);
    check_eq(h.read_reg32(kRegShutterLatch), 1u, "shutter W1C refused while stuck");
    h.shutter_stuck = false;
    h.step_cycles(4);
    h.write_reg32(kRegShutterLatch, 1u);
    check_eq(h.read_reg32(kRegShutterLatch), 0u, "shutter W1C clears after sensor closes");
    h.write_reg32(kRegSysCtl, 0x4);
    h.step_cycles(2);
    check(!t->saf01_fault_latched_o, "SAF-01 cleared after shutter recovered");
    const uint32_t st = h.read_reg32(kRegStatus);
    check(((st >> 2) & 1u) && !((st >> 3) & 1u) && !((st >> 9) & 1u), "status: interlock OK, no fault");
}

}  // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    DiagHarness h;
#ifdef DIAG_FAT_FORCE_FAIL
    check(false, "DIAG_FAT_FORCE_FAIL defined: deliberate failure to prove exit code 1");
#endif
    test_identity_and_dna(h);
    test_crc(h);
    test_pacer(h);
    test_loopback(h);
    test_saf01_inject(h);
    test_estop(h);
    test_shutter(h);

    std::printf("FpgaDiagFatVerilatorTestSuite: %d/%d checks passed (%llu cycles simulated)\n",
                g_checks - g_failures, g_checks, static_cast<unsigned long long>(h.cycles()));
    if (g_failures != 0) {
        std::printf("FpgaDiagFatVerilatorTestSuite: FAILED (%d failures)\n", g_failures);
        return 1;
    }
    std::printf("FpgaDiagFatVerilatorTestSuite: ALL CHECKS PASSED\n");
    return 0;
}
