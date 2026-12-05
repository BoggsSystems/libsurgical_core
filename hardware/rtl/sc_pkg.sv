// SmartMohs FPGA SystemVerilog Package
// Shared constants, BAR0 register offsets, packed frame formats, and safety enums.
// Compatible with Vivado, Verilator, and Icarus Verilog (-g2012).

package sc_pkg;

    // Clock & Timing Parameters (100 MHz system clock default)
    localparam int unsigned SYS_CLK_HZ          = 100_000_000;
    localparam int unsigned PACER_HZ            = 20_000;        // 50 us frame period
    localparam int unsigned PACER_CYCLES        = SYS_CLK_HZ / PACER_HZ; // 5000 cycles @ 100 MHz
    localparam int unsigned XY2_HALF_BIT_CYCLES = 25;            // 100 MHz / (2 * 25) = 2.0 MHz XY2-100 clock

    // Safety Thresholds (SAF-01)
    localparam int unsigned MAX_MOTION_UM       = 100;           // 0.1 mm = 100 um
    localparam int unsigned WATCHDOG_TIMEOUT_MS = 10;            // 10 ms default heartbeat timeout
    localparam int unsigned WATCHDOG_CYCLES     = (SYS_CLK_HZ / 1000) * WATCHDOG_TIMEOUT_MS;
    localparam int unsigned SHUTTER_MAX_CYCLES  = 200_000;       // 2 ms @ 100 MHz

    // Hardware IDs
    localparam logic [31:0] MAGIC_ID_VAL        = 32'h534D_4F48; // "SCOR"
    localparam logic [31:0] FIRMWARE_VER_VAL    = 32'h0001_0000; // v1.0.0

    // BAR0 Register Offsets (matches FPGARegisters & surgical_fpga_uapi.h)
    localparam logic [11:0] REG_FPGA_MAGIC_ID          = 12'h000;
    localparam logic [11:0] REG_FIRMWARE_VERSION       = 12'h004;
    localparam logic [11:0] REG_SYSTEM_CONTROL         = 12'h008; // [0]: Arm, [1]: LaserEn, [2]: ResetInterlock
    localparam logic [11:0] REG_STATUS_FLAGS           = 12'h00C; // [0]: Ready, [1]: LaserAct, [2]: InterlockOK, [3]: Empty, [4]: Full
    localparam logic [11:0] REG_SHUTTER_STATE          = 12'h010;
    localparam logic [11:0] REG_WATCHDOG_HEARTBEAT     = 12'h014;
    localparam logic [11:0] REG_INTERLOCK_CAUSE        = 12'h018;
    localparam logic [11:0] REG_GALVO_QUEUE_HEAD       = 12'h020;
    localparam logic [11:0] REG_GALVO_QUEUE_TAIL       = 12'h024;
    localparam logic [11:0] REG_ESTOP_STATE            = 12'h028;
    localparam logic [11:0] REG_MOTION_DISPLACEMENT_UM = 12'h02C;
    localparam logic [11:0] REG_CRATER_DEPTH_UM        = 12'h030;
    localparam logic [11:0] REG_ENERGY_DELIVERED_UJ    = 12'h034;
    localparam logic [11:0] REG_VAPORIZED_VOXELS       = 12'h038;

    // Host-to-FPGA 64-bit Frame FIFO Push Port
    localparam logic [11:0] REG_FIFO_PUSH_LO           = 12'h040;
    localparam logic [11:0] REG_FIFO_PUSH_HI           = 12'h044; // Writing HI commits 64-bit frame
    localparam logic [11:0] REG_FIFO_DEPTH             = 12'h048;
    localparam logic [11:0] REG_FIFO_CTRL              = 12'h04C; // [0]: Flush FIFO

    // Shutter State Enum (matches SmartMohs::HAL::ShutterState)
    typedef enum logic [1:0] {
        SHUTTER_DROPPED_SAFE  = 2'd0,
        SHUTTER_ARMED         = 2'd1,
        SHUTTER_OPEN_FIRING   = 2'd2,
        SHUTTER_FAULT_TRIPPED = 2'd3
    } shutter_state_t;

    // Interlock Cause Enum (matches SmartMohs::HAL::InterlockCause)
    typedef enum logic [2:0] {
        CAUSE_NONE                 = 3'd0,
        CAUSE_E_STOP_BUTTON        = 3'd1,
        CAUSE_MOTION_WATCHDOG      = 3'd2,
        CAUSE_FOOT_PEDAL_RELEASE   = 3'd3,
        CAUSE_WATCHDOG_TIMEOUT     = 3'd4,
        CAUSE_OPTICAL_FIBER_BREAK  = 3'd5,
        CAUSE_GALVO_POSITION_ERROR = 3'd6
    } interlock_cause_t;

    // 64-bit Packed Galvo Frame (Host C++ -> FPGA FIFO)
    // Bits [15:0]  : x_counts (signed 16-bit XY2-100 position)
    // Bits [31:16] : y_counts (signed 16-bit XY2-100 position)
    // Bits [47:32] : power_dac (unsigned 16-bit pulse energy/power)
    // Bit  [48]    : laser_gate (1 = fire, 0 = slew)
    // Bit  [49]    : is_positive_margin
    // Bits [52:50] : xy2_ctrl (3-bit XY2-100 header, typically 3'b001)
    // Bits [63:53] : reserved (0)
    typedef struct packed {
        logic [10:0] reserved;
        logic [2:0]  xy2_ctrl;
        logic        is_positive_margin;
        logic        laser_gate;
        logic [15:0] power_dac;
        logic [15:0] y_counts;
        logic [15:0] x_counts;
    } galvo_frame_t;

endpackage : sc_pkg
