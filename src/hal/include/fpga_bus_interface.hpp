#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace SurgicalCore::HAL {

// AMD Zynq UltraScale+ Memory-Mapped PCIe BAR0 Register Offsets
namespace FPGARegisters {
    inline constexpr uint32_t REG_FPGA_MAGIC_ID         = 0x0000; // Expected: 0x53434F52 ("SCOR")
    inline constexpr uint32_t REG_FIRMWARE_VERSION      = 0x0004; // e.g. 0x00010000 (v1.0.0)
    inline constexpr uint32_t REG_SYSTEM_CONTROL       = 0x0008; // Bit 0: Master Arm, Bit 1: Laser Enable, Bit 2: Reset
    inline constexpr uint32_t REG_STATUS_FLAGS          = 0x000C; // Bit 0: Ready, Bit 1: Laser Active, Bit 2: Interlock Ok
    inline constexpr uint32_t REG_SHUTTER_STATE         = 0x0010; // 0: Safe/Dropped, 1: Armed, 2: Open/Firing, 3: Fault
    inline constexpr uint32_t REG_WATCHDOG_HEARTBEAT    = 0x0014; // Host writes timestamp; timeout trips interlock
    inline constexpr uint32_t REG_INTERLOCK_CAUSE       = 0x0018; // Latched fault cause
    inline constexpr uint32_t REG_GALVO_QUEUE_HEAD      = 0x0020; // Galvo command queue head index
    inline constexpr uint32_t REG_GALVO_QUEUE_TAIL      = 0x0024; // Galvo command queue tail index
    inline constexpr uint32_t REG_ESTOP_STATE           = 0x0028; // Physical E-Stop button loop state (0=Open/Tripped, 1=Closed/OK)
    inline constexpr uint32_t REG_MOTION_DISPLACEMENT_UM= 0x002C; // Injected displacement in microns
    inline constexpr uint32_t REG_CRATER_DEPTH_UM       = 0x0030; // Accumulated crater depth in microns
    inline constexpr uint32_t REG_ENERGY_DELIVERED_UJ   = 0x0034; // Cumulative delivered optical energy in uJ
    inline constexpr uint32_t REG_VAPORIZED_VOXELS      = 0x0038; // Count of vaporized cellular voxels
    inline constexpr uint32_t REG_FIFO_PUSH_LO          = 0x0040; // Lower 32 bits of 64-bit packed galvo frame
    inline constexpr uint32_t REG_FIFO_PUSH_HI          = 0x0044; // Upper 32 bits; write commits frame to FIFO
    inline constexpr uint32_t REG_FIFO_DEPTH            = 0x0048; // Current FIFO occupancy
    inline constexpr uint32_t REG_FIFO_CTRL             = 0x004C; // Bit 0: Flush FIFO
}

enum class ShutterState : uint32_t {
    DROPPED_SAFE = 0,
    ARMED = 1,
    OPEN_FIRING = 2,
    FAULT_TRIPPED = 3
};

enum class InterlockCause : uint32_t {
    NONE = 0,
    E_STOP_BUTTON = 1,
    MOTION_WATCHDOG = 2,
    FOOT_PEDAL_RELEASE = 3,
    WATCHDOG_TIMEOUT = 4,
    OPTICAL_FIBER_BREAK = 5,
    GALVO_POSITION_ERROR = 6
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
    ShutterState shutter_state{ShutterState::DROPPED_SAFE};
    InterlockCause active_fault{InterlockCause::NONE};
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
};

} // namespace SurgicalCore::HAL
