// SurgicalCore FPGA SystemVerilog Package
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
    localparam int unsigned SHUTTER_MAX_CYCLES  = 600_000;       // 6.0 ms max mechanical transit @ 100 MHz (3.8 ms nominal)

    // Hardware IDs
    localparam logic [31:0] MAGIC_ID_VAL        = 32'h5343_4F52; // "SCOR"
    localparam logic [31:0] FIRMWARE_VER_VAL    = 32'h0001_0000; // v1.0.0

    // BAR0 Register Offsets (matches FPGARegisters & surgical_fpga_uapi.h)
    localparam logic [11:0] REG_FPGA_MAGIC_ID          = 12'h000;
    localparam logic [11:0] REG_FIRMWARE_VERSION       = 12'h004;
    localparam logic [11:0] REG_SYSTEM_CONTROL         = 12'h008; // [0]: Arm, [1]: LaserEn, [2]: ResetInterlock
    localparam logic [11:0] REG_STATUS_FLAGS           = 12'h00C; // [0]: Ready, [1]: LaserAct, [2]: InterlockOK, [3]: Empty, [4]: Full
    localparam logic [11:0] REG_SHUTTER_STATE          = 12'h010;
    localparam logic [11:0] REG_WATCHDOG_HEARTBEAT     = 12'h014;
    localparam logic [11:0] REG_INTERLOCK_CAUSE        = 12'h018;
    localparam logic [11:0] REG_AOM_RF_STATE           = 12'h01C; // Stage 1 electronic AOM gate (<1 us)
    localparam logic [11:0] REG_GALVO_QUEUE_HEAD       = 12'h020;
    localparam logic [11:0] REG_GALVO_QUEUE_TAIL       = 12'h024;
    localparam logic [11:0] REG_ESTOP_STATE            = 12'h028;
    localparam logic [11:0] REG_MOTION_DISPLACEMENT_UM = 12'h02C;
    localparam logic [11:0] REG_CRATER_DEPTH_UM        = 12'h030;
    localparam logic [11:0] REG_ENERGY_DELIVERED_UJ    = 12'h034;
    localparam logic [11:0] REG_VAPORIZED_VOXELS       = 12'h038;
    localparam logic [11:0] REG_MOTION_LIMIT_UM        = 12'h03C; // Programmable residual trip ceiling

    // Host-to-FPGA 64-bit Frame FIFO Push Port
    localparam logic [11:0] REG_FIFO_PUSH_LO           = 12'h040;
    localparam logic [11:0] REG_FIFO_PUSH_HI           = 12'h044; // Writing HI commits 64-bit frame
    localparam logic [11:0] REG_FIFO_DEPTH             = 12'h048;
    localparam logic [11:0] REG_FIFO_CTRL              = 12'h04C; // [0]: Flush FIFO

    // Generic 4-Channel Pneumatic Manifold Pressure ADCs & Purge Flow
    localparam logic [11:0] REG_PNEUMATIC_CH0_MMHG     = 12'h050;
    localparam logic [11:0] REG_PNEUMATIC_CH1_MMHG     = 12'h054;
    localparam logic [11:0] REG_PNEUMATIC_CH2_MMHG     = 12'h058;
    localparam logic [11:0] REG_PNEUMATIC_CH3_MMHG     = 12'h05C;
    localparam logic [11:0] REG_DRY_PURGE_MLPM         = 12'h060;
    localparam logic [11:0] REG_STAGE_TILE_X_UM        = 12'h064; // Internal 2-axis piezo carriage X (signed um)
    localparam logic [11:0] REG_STAGE_TILE_Y_UM        = 12'h068; // Internal 2-axis piezo carriage Y (signed um)
    localparam logic [11:0] REG_MANIFOLD_VENT_ALLOW    = 12'h06C; // 0 = Plume flush locked, 1 = Safe to vent suction
    localparam logic [11:0] REG_AIMING_BEAM_CTRL       = 12'h070; // Coaxial Class 2 aiming reticle enable (when AOM blanked)
    localparam logic [11:0] REG_AIMING_BEAM_XY         = 12'h074; // Packed (x_um[15:0], y_um[31:16]) reticle target

    // Multi-Modal v1.0 Safety & Multi-PHY Registers
    localparam logic [11:0] REG_MIN_SDF_UM             = 12'h078; // Current 3D signed-distance clearance (signed um, default 10000)
    localparam logic [11:0] REG_SAFETY_FLOOR_UM        = 12'h07C; // Programmable min SDF floor ceiling (um; 0 = disabled)
    localparam logic [11:0] REG_PACER_CYCLES           = 12'h080; // Programmable pacer cycles per FIFO pop (0 = PACER_CYCLES)
    localparam logic [11:0] REG_ACTIVE_PHY_MASK        = 12'h084; // [5:0]: Enabled PHY mask, [30]: UnderrunCheckEn, [31]: ParityCheckEn
    localparam logic [11:0] REG_FAULT_CLK_DELTA        = 12'h088; // Latched clock-cycle delta from fault detection to gate cutoff

    // SC-200 REV 2.2: 57-bit Xilinx 7-Series DNA_PORT silicon identity (read-only)
    localparam logic [11:0] REG_SILICON_DNA_LO         = 12'h08C; // dna_val[31:0]
    localparam logic [11:0] REG_SILICON_DNA_HI         = 12'h090; // [24:0]: dna_val[56:32], [30:25]: 0, [31]: dna_valid

    // Deterministic simulation DNA (VERILATOR / SIMULATION / Icarus builds only)
    localparam logic [56:0] SIM_SILICON_DNA_VAL        = 57'h1A2B3C4D5E6F789;

    localparam logic [31:0] DEFAULT_MIN_SDF_UM         = 32'd10000;
    localparam logic [31:0] DEFAULT_ACTIVE_PHY_MASK    = 32'h0000_003F;

    // Stage 1 Electronic AOM Gate Enum (<1 us RF blanking)
    typedef enum logic [1:0] {
        AOM_BLANKED_SAFE   = 2'd0,
        AOM_ARMED_GATED    = 2'd1,
        AOM_ACTIVE_PULSING = 2'd2
    } aom_rf_state_t;

    // Shutter State Enum (matches SurgicalCore::HAL::ShutterState)
    typedef enum logic [1:0] {
        SHUTTER_DROPPED_SAFE  = 2'd0,
        SHUTTER_ARMED         = 2'd1,
        SHUTTER_OPEN_FIRING   = 2'd2,
        SHUTTER_FAULT_TRIPPED = 2'd3
    } shutter_state_t;

    // Multi-Modal Actuator PHY Identifiers
    typedef enum logic [3:0] {
        PHY_XY2_100      = 4'd0,
        PHY_HIFU_SPI     = 4'd1,
        PHY_ROBOT_CANFD  = 4'd2,
        PHY_PIEZO_DAC    = 4'd3,
        PHY_IRE_HV       = 4'd4,
        PHY_FLUIDICS_PWM = 4'd5
    } phy_id_t;

    // Interlock Cause Enum (matches SurgicalCore::HAL::InterlockCause)
    typedef enum logic [3:0] {
        CAUSE_NONE                 = 4'd0,
        CAUSE_E_STOP_BUTTON        = 4'd1,
        CAUSE_MOTION_WATCHDOG      = 4'd2,
        CAUSE_FOOT_PEDAL_RELEASE   = 4'd3,
        CAUSE_WATCHDOG_TIMEOUT     = 4'd4,
        CAUSE_OPTICAL_FIBER_BREAK  = 4'd5,
        CAUSE_GALVO_POSITION_ERROR = 4'd6,
        CAUSE_SHUTTER_STUCK_OPEN   = 4'd7,
        CAUSE_SDF_FLOOR_BREACH     = 4'd8,
        CAUSE_FRAME_PARITY_ERR     = 4'd9,
        CAUSE_FIFO_UNDERRUN        = 4'd10,
        CAUSE_ECG_WINDOW_VETO      = 4'd11
    } interlock_cause_t;

    // Legacy 64-bit Packed Galvo Frame (Host C++ -> FPGA FIFO)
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

    // Universal 64-bit Multi-PHY Packed Actuator Frame (SurgicalCore OS v1.0)
    // Bit  [63]    : even_parity (even parity across bits [62:0], so ^raw[63:0] == 1'b0)
    // Bits [62:57] : seq_id (6-bit rolling sequence counter)
    // Bits [56:53] : phy_id (phy_id_t: 0=XY2_100, 1=HIFU_SPI, 2=ROBOT_CANFD, 3=PIEZO_DAC, 4=IRE_HV, 5=FLUIDICS_PWM)
    // Bits [52:50] : phy_submode (3-bit protocol control; 3'b001 for XY2-100)
    // Bit  [49]    : is_positive_margin
    // Bit  [48]    : actuation_gate (laser_gate / RF gate / HV pulse gate)
    // Bits [47:32] : ch_c_counts (power_dac / amplitude / Z / HV voltage)
    // Bits [31:16] : ch_b_counts (y_counts / phase B / pulse width)
    // Bits [15:0]  : ch_a_counts (x_counts / phase A / electrode mask)
    typedef struct packed {
        logic        even_parity;
        logic [5:0]  seq_id;
        logic [3:0]  phy_id;
        logic [2:0]  phy_submode;
        logic        is_positive_margin;
        logic        actuation_gate;
        logic [15:0] ch_c_counts;
        logic [15:0] ch_b_counts;
        logic [15:0] ch_a_counts;
    } actuator_frame_t;

endpackage : sc_pkg

// =============================================================================
// sc_dna_port_reader: 57-bit Xilinx 7-Series DNA_PORT readout FSM.
// Lives in sc_pkg.sv so every RTL compile list (Vivado, Verilator, Icarus) picks
// it up automatically.
//   - VERILATOR / SIMULATION / __ICARUS__: returns SIM_SILICON_DNA_VAL a few
//     cycles after reset (deterministic, never claims real silicon identity).
//   - Synthesis: instantiates the real DNA_PORT primitive (UG470), clocked at
//     clk/2 (DNA_PORT Fmax = 100 MHz), READ-load then 56 SHIFT pulses MSB-first.
//     IRON-BIRD-VERIFY: compare BAR0 0x08C/0x090 with Vivado HW Manager DNA.
// =============================================================================
`ifdef VERILATOR
    `define SC_DNA_SIM_MODEL
`endif
`ifdef SIMULATION
    `define SC_DNA_SIM_MODEL
`endif
`ifdef __ICARUS__
    `define SC_DNA_SIM_MODEL
`endif

/* verilator lint_off DECLFILENAME */
module sc_dna_port_reader (
    input  logic        clk,
    input  logic        rst_n,
    output logic [56:0] dna_val_o,
    output logic        dna_valid_o
);
`ifdef SC_DNA_SIM_MODEL
    logic [3:0] settle_cnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            settle_cnt  <= 4'd0;
            dna_val_o   <= 57'd0;
            dna_valid_o <= 1'b0;
        end else if (settle_cnt != 4'd4) begin
            settle_cnt <= settle_cnt + 4'd1;
        end else begin
            dna_val_o   <= sc_pkg::SIM_SILICON_DNA_VAL;
            dna_valid_o <= 1'b1;
        end
    end
`else
    // DNA_PORT is clocked by a registered clk/2 enable phase.
    logic       dna_clk;
    logic       dna_read;
    logic       dna_shift;
    logic       dna_dout;
    logic [5:0] bit_cnt;
    logic [56:0] shreg;
    typedef enum logic [1:0] { DNA_IDLE, DNA_LOAD, DNA_SHIFT, DNA_DONE } dna_state_t;
    dna_state_t state;

    DNA_PORT #(
        .SIM_DNA_VALUE (57'h000000000000000)
    ) u_dna_port (
        .DOUT  (dna_dout),
        .CLK   (dna_clk),
        .DIN   (1'b0),
        .READ  (dna_read),
        .SHIFT (dna_shift)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dna_clk     <= 1'b0;
            dna_read    <= 1'b0;
            dna_shift   <= 1'b0;
            bit_cnt     <= 6'd0;
            shreg       <= 57'd0;
            state       <= DNA_IDLE;
            dna_val_o   <= 57'd0;
            dna_valid_o <= 1'b0;
        end else begin
            dna_clk <= ~dna_clk;
            // Update control/sample only on the falling phase of dna_clk (dna_clk == 1 -> 0)
            if (dna_clk) begin
                case (state)
                    DNA_IDLE: begin
                        dna_read <= 1'b1;
                        state    <= DNA_LOAD;
                    end
                    DNA_LOAD: begin
                        // READ was sampled on the last DNA_PORT rising edge: DOUT = dna[56]
                        dna_read  <= 1'b0;
                        dna_shift <= 1'b1;
                        shreg     <= {shreg[55:0], dna_dout};
                        bit_cnt   <= 6'd1;
                        state     <= DNA_SHIFT;
                    end
                    DNA_SHIFT: begin
                        shreg   <= {shreg[55:0], dna_dout};
                        bit_cnt <= bit_cnt + 6'd1;
                        if (bit_cnt == 6'd56) begin
                            dna_shift <= 1'b0;
                            state     <= DNA_DONE;
                        end
                    end
                    DNA_DONE: begin
                        dna_val_o   <= shreg;
                        dna_valid_o <= 1'b1;
                    end
                    default: state <= DNA_IDLE;
                endcase
            end
        end
    end
`endif
endmodule : sc_dna_port_reader
/* verilator lint_on DECLFILENAME */
