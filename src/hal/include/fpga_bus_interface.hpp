#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

namespace SurgicalCore::HAL {

// SC-200 REV 2.2 Xilinx Artix-7 (Trenz TE0712-02, XC7A100T-2FGG484I) PCIe Gen2 (5.0 GT/s,
// x1/x2/x4, 100 MHz HCSL REFCLK) Memory-Mapped BAR0 Register Offsets
namespace FPGARegisters {
    inline constexpr uint32_t REG_FPGA_MAGIC_ID         = 0x0000; // Expected: 0x53434F52 ("SCOR")
    inline constexpr uint32_t REG_FIRMWARE_VERSION      = 0x0004; // e.g. 0x00010000 (v1.0.0)
    inline constexpr uint32_t REG_SYSTEM_CONTROL       = 0x0008; // Bit 0: Master Arm, Bit 1: Laser Enable, Bit 2: Reset
    inline constexpr uint32_t REG_STATUS_FLAGS          = 0x000C; // Bit 0: Ready, Bit 1: Laser Active, Bit 2: Interlock Ok
    inline constexpr uint32_t REG_SHUTTER_STATE         = 0x0010; // 0: Safe/Dropped, 1: Armed, 2: Open/Firing, 3: Fault
    inline constexpr uint32_t REG_WATCHDOG_HEARTBEAT    = 0x0014; // Host writes timestamp; timeout trips interlock
    inline constexpr uint32_t REG_INTERLOCK_CAUSE       = 0x0018; // Latched fault cause
    inline constexpr uint32_t REG_AOM_RF_STATE          = 0x001C; // Stage 1 electronic AOM gate (<1.0 us RF blanking)
    inline constexpr uint32_t REG_GALVO_QUEUE_HEAD      = 0x0020; // Galvo command queue head index
    inline constexpr uint32_t REG_GALVO_QUEUE_TAIL      = 0x0024; // Galvo command queue tail index
    inline constexpr uint32_t REG_ESTOP_STATE           = 0x0028; // Physical E-Stop button loop state (0=Open/Tripped, 1=Closed/OK)
    inline constexpr uint32_t REG_MOTION_DISPLACEMENT_UM= 0x002C; // Injected displacement in microns
    inline constexpr uint32_t REG_CRATER_DEPTH_UM       = 0x0030; // Accumulated crater depth in microns
    inline constexpr uint32_t REG_ENERGY_DELIVERED_UJ   = 0x0034; // Cumulative delivered optical energy in uJ
    inline constexpr uint32_t REG_VAPORIZED_VOXELS      = 0x0038; // Count of vaporized cellular voxels
    inline constexpr uint32_t REG_MOTION_LIMIT_UM       = 0x003C; // Provisioned residual motion ceiling (um)
    inline constexpr uint32_t REG_FIFO_PUSH_LO          = 0x0040; // Lower 32 bits of 64-bit packed galvo frame
    inline constexpr uint32_t REG_FIFO_PUSH_HI          = 0x0044; // Upper 32 bits; write commits frame to FIFO
    inline constexpr uint32_t REG_FIFO_DEPTH            = 0x0048; // Current FIFO occupancy
    inline constexpr uint32_t REG_FIFO_CTRL             = 0x004C; // Bit 0: Flush FIFO
    inline constexpr uint32_t REG_PNEUMATIC_CH0_MMHG    = 0x0050; // Generic handpiece pneumatic channel 0 (mmHg * 10)
    inline constexpr uint32_t REG_PNEUMATIC_CH1_MMHG    = 0x0054; // Generic handpiece pneumatic channel 1 (mmHg * 10)
    inline constexpr uint32_t REG_PNEUMATIC_CH2_MMHG    = 0x0058; // Generic handpiece pneumatic channel 2 (mmHg * 10)
    inline constexpr uint32_t REG_PNEUMATIC_CH3_MMHG    = 0x005C; // Generic handpiece pneumatic channel 3 (mmHg * 10)
    inline constexpr uint32_t REG_DRY_PURGE_MLPM        = 0x0060; // Coaxial dry gas purge flow (mL/min)
    inline constexpr uint32_t REG_STAGE_TILE_X_UM       = 0x0064; // Internal 2-axis micro-stage X offset (signed um)
    inline constexpr uint32_t REG_STAGE_TILE_Y_UM       = 0x0068; // Internal 2-axis micro-stage Y offset (signed um)
    inline constexpr uint32_t REG_MANIFOLD_VENT_ALLOW   = 0x006C; // 0 = Plume flush locked, 1 = Safe to vent vacuum
    inline constexpr uint32_t REG_AIMING_BEAM_CTRL      = 0x0070; // Coaxial aiming diode enable (1 = On when AOM blanked)
    inline constexpr uint32_t REG_AIMING_BEAM_XY        = 0x0074; // Packed aiming reticle target coordinates

    // Multi-Modal SurgicalCore OS v1.0 BAR0 Registers
    inline constexpr uint32_t REG_MIN_SDF_UM            = 0x0078; // Current 3D signed-distance clearance (signed um, default 10000)
    inline constexpr uint32_t REG_SAFETY_FLOOR_UM       = 0x007C; // Programmable minimum SDF safety floor ceiling (um; 0 = disabled)
    inline constexpr uint32_t REG_PACER_CYCLES          = 0x0080; // Programmable pacer clock cycles per FIFO pop (0 = 5000 [20 kHz])
    inline constexpr uint32_t REG_ACTIVE_PHY_MASK       = 0x0084; // [5:0]: Enabled PHYs, [30]: UnderrunCheckEn, [31]: ParityCheckEn
    inline constexpr uint32_t REG_FAULT_CLK_DELTA       = 0x0088; // Latched clock-cycle delta from fault detection to gate cutoff (<= 2)

    // SC-200 REV 2.2: 57-bit Xilinx 7-Series DNA_PORT silicon identity (read-only)
    inline constexpr uint32_t REG_SILICON_DNA_LO        = 0x008C; // dna_val[31:0]
    inline constexpr uint32_t REG_SILICON_DNA_HI        = 0x0090; // [24:0]: dna_val[56:32], [30:25]: 0, [31]: dna_valid
}

/// Bit-exact decoding helpers for the 57-bit DNA_PORT registers (REG_SILICON_DNA_LO/HI).
namespace SiliconDna {
    inline constexpr uint32_t kHiValidBit  = 0x8000'0000U;
    inline constexpr uint32_t kHiDnaMask   = 0x01FF'FFFFU;          // 25 bits: dna_val[56:32]
    inline constexpr uint64_t kDna57Mask   = 0x01FF'FFFF'FFFF'FFFFULL;
    /// Deterministic simulation DNA returned by RTL under VERILATOR/SIMULATION and by VirtualFPGABus.
    inline constexpr uint64_t kSimulationDna57 = 0x1A2B3C4D5E6F789ULL;

    [[nodiscard]] constexpr uint64_t decode(uint32_t lo, uint32_t hi) noexcept {
        return (static_cast<uint64_t>(hi & kHiDnaMask) << 32) | static_cast<uint64_t>(lo);
    }
    [[nodiscard]] constexpr bool is_valid(uint32_t hi) noexcept { return (hi & kHiValidBit) != 0U; }
    [[nodiscard]] constexpr uint32_t encode_lo(uint64_t dna57) noexcept {
        return static_cast<uint32_t>(dna57 & 0xFFFF'FFFFULL);
    }
    [[nodiscard]] constexpr uint32_t encode_hi(uint64_t dna57, bool valid) noexcept {
        return static_cast<uint32_t>((dna57 >> 32) & kHiDnaMask) | (valid ? kHiValidBit : 0U);
    }
    static_assert(encode_lo(kSimulationDna57) == 0xD5E6F789U, "DNA_LO bit-slice");
    static_assert(encode_hi(kSimulationDna57, true) == 0x81A2B3C4U, "DNA_HI bit-slice");
    static_assert(decode(0xD5E6F789U, 0x81A2B3C4U) == kSimulationDna57, "DNA round-trip");
}

/// SC-200 REV 2.2 PCIe link contract: Gen2 (5.0 GT/s) only, never Gen3 (8.0 GT/s).
namespace PcieLinkContract {
    inline constexpr float    kExpectedSpeedGts   = 5.0f;  // PCI_EXP_LNKSTA_CLS_5_0GB
    inline constexpr float    kDegradedGen1Gts    = 2.5f;  // PCI_EXP_LNKSTA_CLS_2_5GB
    inline constexpr uint32_t kDefaultLinkWidth   = 4U;    // PCIE_LINK_WIDTH default (x1/x2/x4 supported)
    inline constexpr float    kRefclkMhz          = 100.0f; // HCSL
}

enum class AomGateState : uint32_t {
    BLANKED_SAFE = 0,
    ARMED_GATED = 1,
    ACTIVE_PULSING = 2
};

enum class ShutterState : uint32_t {
    DROPPED_SAFE = 0,
    ARMED = 1,
    OPEN_FIRING = 2,
    FAULT_TRIPPED = 3,
    CLOSING_TRANSIT = 4
};

enum class InterlockCause : uint32_t {
    NONE = 0,
    E_STOP_BUTTON = 1,
    MOTION_WATCHDOG = 2,
    FOOT_PEDAL_RELEASE = 3,
    WATCHDOG_TIMEOUT = 4,
    OPTICAL_FIBER_BREAK = 5,
    GALVO_POSITION_ERROR = 6,
    SHUTTER_STUCK_OPEN = 7,
    SDF_FLOOR_BREACH = 8,
    FRAME_PARITY_ERROR = 9,
    FIFO_UNDERRUN = 10,
    ECG_WINDOW_VETO = 11
};

struct GalvoCommand {
    float x_um{0.0f};
    float y_um{0.0f};
    float z_um{0.0f};
    float energy_uj{1.5f};          // Microjoules per pulse
    uint16_t dwell_time_us{10};     // Spot dwell time in microseconds
    bool is_positive_margin{true};
};

struct CraterTelemetry {
    uint32_t crater_depth_um{0};
    uint32_t energy_delivered_uj{0};
    uint32_t vaporized_voxels{0};
    uint32_t executed_commands{0};
    uint32_t queue_depth{0};
};

struct InterlockStatus {
    bool is_cleared{false};
    AomGateState aom_state{AomGateState::BLANKED_SAFE};
    ShutterState shutter_state{ShutterState::DROPPED_SAFE};
    InterlockCause active_fault{InterlockCause::NONE};
    float aom_cutoff_latency_us{0.38f};      // Stage 1 electronic AOM RF blanking (< 1.0 us)
    float shutter_close_time_ms{3.80f};      // Stage 2 physical 24V blade drop (~3.8 ms)
    uint64_t last_heartbeat_timestamp_ns{0};
    uint32_t queue_pending_commands{0};
};

class IFPGABus {
public:
    virtual ~IFPGABus() = default;

    virtual uint32_t read_reg32(uint32_t offset) = 0;
    virtual void write_reg32(uint32_t offset, uint32_t value) = 0;

    // Galvo command queue interface
    virtual bool submit_galvo_command(const GalvoCommand& cmd) = 0;
    virtual bool submit_galvo_burst(const std::vector<GalvoCommand>& cmds) {
        for (const auto& cmd : cmds) {
            if (!submit_galvo_command(cmd)) return false;
        }
        return true;
    }
    virtual uint32_t get_galvo_queue_depth() const = 0;
    virtual void flush_galvo_queue() = 0;
    virtual CraterTelemetry get_crater_telemetry() {
        return CraterTelemetry{};
    }

    // Safety Interlocks
    virtual void feed_watchdog(uint64_t timestamp_ns) = 0;
    virtual InterlockStatus get_interlock_status() = 0;
    virtual void trip_interlock(InterlockCause cause) = 0;
    virtual bool reset_interlock() = 0;
    virtual void set_simulated_shutter_stuck(bool stuck) { (void)stuck; }
    virtual void set_ecg_rwave_window_ok(bool ok) { (void)ok; }
    [[nodiscard]] virtual bool get_ecg_rwave_window_ok() const { return true; }
    virtual bool complete_post_ablation_flush(float flush_duration_s, float ulpa_flow_lpm) {
        (void)flush_duration_s;
        (void)ulpa_flow_lpm;
        return true;
    }

    // ------------------------------------------------------------------------------------------
    // Backend-agnostic hardware-time & physical-pin hooks (VirtualFPGABus, VerilatorFPGABus,
    // LinuxFPGABus). Defaults model a wall-clock physical device with no pin-injection access.
    // ------------------------------------------------------------------------------------------

    /// Human-readable backend identity (e.g. "VerilatorFPGABus").
    [[nodiscard]] virtual const char* backend_name() const noexcept { return "IFPGABus"; }

    /// Requests a hardware heartbeat watchdog window (backends with a synthesized fixed window ignore it).
    virtual void set_watchdog_timeout_ms(uint32_t timeout_ms) { (void)timeout_ms; }

    /// Number of 64-bit actuator frames actually launched into PHY `phy_id` by the hardware pacer.
    [[nodiscard]] virtual uint32_t get_phy_frames_dispatched(uint8_t phy_id) const {
        (void)phy_id;
        return 0U;
    }

    /// Lets the hardware run for `duration_ns` of its own time base (wall clock for physical/virtual
    /// devices, simulated clock cycles for cycle-accurate RTL backends).
    virtual void advance_hardware_time_ns(uint64_t duration_ns) {
        std::this_thread::sleep_for(std::chrono::nanoseconds(duration_ns));
    }

    /// Blocks until every committed BAR0 FIFO frame has been consumed by the hardware pacer
    /// (or SAF-01 trips). Immediate-dispatch backends return at once.
    virtual void await_actuator_dispatch() {}

    /// Physical Zone-A safety loop pins (fault-pin injection on simulated backends; no-op on silicon).
    virtual void set_estop_loop_closed(bool closed_ok) { (void)closed_ok; }
    virtual void set_foot_pedal_pressed(bool pressed) { (void)pressed; }
    virtual void set_fiber_intact(bool intact) { (void)intact; }
    /// GLV-01 XY2-100 status channel following-error line (active-high galvo position fault).
    virtual void set_galvo_following_error(bool fault) { (void)fault; }

    /// Reads the 57-bit Xilinx DNA_PORT identity from BAR0 0x08C / 0x090.
    [[nodiscard]] uint64_t read_silicon_dna(bool* out_valid = nullptr) {
        const uint32_t lo = read_reg32(FPGARegisters::REG_SILICON_DNA_LO);
        const uint32_t hi = read_reg32(FPGARegisters::REG_SILICON_DNA_HI);
        // All-ones (PCIe master abort) or non-zero reserved bits [30:25] => invalid
        const bool reserved_clear = (hi & 0x7E00'0000U) == 0U;
        if (out_valid != nullptr) {
            *out_valid = reserved_clear && SiliconDna::is_valid(hi);
        }
        return SiliconDna::decode(lo, hi);
    }
};

} // namespace SurgicalCore::HAL
