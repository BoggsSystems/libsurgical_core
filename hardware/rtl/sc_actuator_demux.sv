// Multi-Modal 64-bit Actuator Frame Demultiplexer & Hardware Even-Parity Verifier
// Routes popped 64-bit FIFO words by phy_id [56:53] across:
//   - PHY 0 (PHY_XY2_100)      -> XY2-100 Galvo + 1030 nm Laser Gate/DAC
//   - PHY 1 (PHY_HIFU_SPI)     -> Phased-Array HIFU SPI + RF Gate/Crowbar
//   - PHY 2 (PHY_ROBOT_CANFD)  -> Robotic Servo CAN-FD + 24V Brake
//   - PHY 3 (PHY_PIEZO_DAC)    -> Piezo Micro-Stage 3-Axis DAC Registers
//   - PHY 4 (PHY_IRE_HV)       -> Cardiac ECG-Gated IRE High-Voltage Pulser
//   - PHY 5 (PHY_FLUIDICS_PWM) -> Irrigation/Suction Fluidics PWM Registers

module sc_actuator_demux
    import sc_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    input  logic        arm_req_i,
    input  logic        interlock_ok_i,
    input  logic        actuation_allow_i,
    input  logic        parity_check_en_i,
    input  logic [31:0] active_phy_mask_i,

    // Pacer / FIFO handshakes
    input  logic        pacer_attempt_i, // Loop-free pre-interlock pop attempt
    input  logic        fifo_pop_i,      // Committed pop (pacer_attempt && interlock_ok)
    input  logic [63:0] fifo_data_i,
    input  logic        pacer_idle_tick_i,

    // Safety error outputs (loop-free)
    output logic        frame_parity_err_o,
    output logic        ire_pulse_attempt_o,

    // PHY 0: XY2-100 + 1030 nm Laser
    output logic        xy2_start_o,
    output logic [2:0]  xy2_ctrl_o,
    output logic [15:0] xy2_x_o,
    output logic [15:0] xy2_y_o,
    output logic        laser_gate_o,
    output logic [15:0] laser_power_dac_o,

    // PHY 1: HIFU SPI
    output logic        hifu_start_o,
    output logic        hifu_gate_o,
    output logic [15:0] hifu_ch_a_o,
    output logic [15:0] hifu_ch_b_o,
    output logic [15:0] hifu_ch_c_o,

    // PHY 2: Robot CAN-FD
    output logic        canfd_start_o,
    output logic        canfd_gate_o,
    output logic [2:0]  canfd_submode_o,
    output logic [15:0] canfd_ch_a_o,
    output logic [15:0] canfd_ch_b_o,
    output logic [15:0] canfd_ch_c_o,

    // PHY 3: Piezo DAC direct register outputs
    output logic        piezo_gate_o,
    output logic [15:0] piezo_dac_a_o,
    output logic [15:0] piezo_dac_b_o,
    output logic [15:0] piezo_dac_c_o,

    // PHY 4: IRE High-Voltage Pulser
    output logic        ire_start_o,
    output logic        ire_gate_o,
    output logic [15:0] ire_ch_a_o,
    output logic [15:0] ire_ch_b_o,
    output logic [15:0] ire_ch_c_o,

    // PHY 5: Fluidics PWM direct register outputs
    output logic        fluidics_gate_o,
    output logic [15:0] fluidics_pwm_a_o,
    output logic [15:0] fluidics_pwm_b_o,
    output logic [15:0] fluidics_pwm_c_o
);

    logic [3:0]  frame_phy_id;
    logic [2:0]  frame_submode;
    logic        frame_gate;
    logic [15:0] frame_ch_a;
    logic [15:0] frame_ch_b;
    logic [15:0] frame_ch_c;
    logic        parity_mismatch;

    logic        xy2_gate_reg;
    logic        piezo_gate_reg;
    logic        fluidics_gate_reg;

    assign frame_phy_id    = fifo_data_i[56:53];
    assign frame_submode   = fifo_data_i[52:50];
    assign frame_gate      = fifo_data_i[48];
    assign frame_ch_c      = fifo_data_i[47:32];
    assign frame_ch_b      = fifo_data_i[31:16];
    assign frame_ch_a      = fifo_data_i[15:0];

    // Even parity over [63:0]: valid frame has ^fifo_data_i == 1'b0
    assign parity_mismatch     = parity_check_en_i && ((^fifo_data_i) != 1'b0);
    assign frame_parity_err_o  = pacer_attempt_i && parity_mismatch;
    assign ire_pulse_attempt_o = pacer_attempt_i && !parity_mismatch &&
                                 active_phy_mask_i[4] && (frame_phy_id == PHY_IRE_HV) && frame_gate;

    // Combinational safety blanking (<10 ns) on direct gate outputs
    assign laser_gate_o    = xy2_gate_reg      && actuation_allow_i;
    assign piezo_gate_o    = piezo_gate_reg    && actuation_allow_i;
    assign fluidics_gate_o = fluidics_gate_reg && actuation_allow_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xy2_start_o       <= 1'b0;
            xy2_ctrl_o        <= 3'b001;
            xy2_x_o           <= 16'd0;
            xy2_y_o           <= 16'd0;
            xy2_gate_reg      <= 1'b0;
            laser_power_dac_o <= 16'd0;

            hifu_start_o      <= 1'b0;
            hifu_gate_o       <= 1'b0;
            hifu_ch_a_o       <= 16'd0;
            hifu_ch_b_o       <= 16'd0;
            hifu_ch_c_o       <= 16'd0;

            canfd_start_o     <= 1'b0;
            canfd_gate_o      <= 1'b0;
            canfd_submode_o   <= 3'd0;
            canfd_ch_a_o      <= 16'd0;
            canfd_ch_b_o      <= 16'd0;
            canfd_ch_c_o      <= 16'd0;

            piezo_gate_reg    <= 1'b0;
            piezo_dac_a_o     <= 16'd0;
            piezo_dac_b_o     <= 16'd0;
            piezo_dac_c_o     <= 16'd0;

            ire_start_o       <= 1'b0;
            ire_gate_o        <= 1'b0;
            ire_ch_a_o        <= 16'd0;
            ire_ch_b_o        <= 16'd0;
            ire_ch_c_o        <= 16'd0;

            fluidics_gate_reg <= 1'b0;
            fluidics_pwm_a_o  <= 16'd0;
            fluidics_pwm_b_o  <= 16'd0;
            fluidics_pwm_c_o  <= 16'd0;
        end else begin
            xy2_start_o   <= 1'b0;
            hifu_start_o  <= 1'b0;
            canfd_start_o <= 1'b0;
            ire_start_o   <= 1'b0;

            if (!interlock_ok_i || !arm_req_i) begin
                xy2_gate_reg      <= 1'b0;
                laser_power_dac_o <= 16'd0;
                piezo_gate_reg    <= 1'b0;
                fluidics_gate_reg <= 1'b0;
            end else if (fifo_pop_i && !parity_mismatch) begin
                case (frame_phy_id)
                    PHY_XY2_100: begin
                        if (active_phy_mask_i[0]) begin
                            xy2_start_o       <= 1'b1;
                            xy2_ctrl_o        <= frame_submode;
                            xy2_x_o           <= frame_ch_a;
                            xy2_y_o           <= frame_ch_b;
                            xy2_gate_reg      <= frame_gate;
                            laser_power_dac_o <= frame_ch_c;
                        end
                    end
                    PHY_HIFU_SPI: begin
                        if (active_phy_mask_i[1]) begin
                            hifu_start_o <= 1'b1;
                            hifu_gate_o  <= frame_gate;
                            hifu_ch_a_o  <= frame_ch_a;
                            hifu_ch_b_o  <= frame_ch_b;
                            hifu_ch_c_o  <= frame_ch_c;
                        end
                    end
                    PHY_ROBOT_CANFD: begin
                        if (active_phy_mask_i[2]) begin
                            canfd_start_o   <= 1'b1;
                            canfd_gate_o    <= frame_gate;
                            canfd_submode_o <= frame_submode;
                            canfd_ch_a_o    <= frame_ch_a;
                            canfd_ch_b_o    <= frame_ch_b;
                            canfd_ch_c_o    <= frame_ch_c;
                        end
                    end
                    PHY_PIEZO_DAC: begin
                        if (active_phy_mask_i[3]) begin
                            piezo_gate_reg <= frame_gate;
                            piezo_dac_a_o  <= frame_ch_a;
                            piezo_dac_b_o  <= frame_ch_b;
                            piezo_dac_c_o  <= frame_ch_c;
                        end
                    end
                    PHY_IRE_HV: begin
                        if (active_phy_mask_i[4]) begin
                            ire_start_o <= 1'b1;
                            ire_gate_o  <= frame_gate;
                            ire_ch_a_o  <= frame_ch_a;
                            ire_ch_b_o  <= frame_ch_b;
                            ire_ch_c_o  <= frame_ch_c;
                        end
                    end
                    PHY_FLUIDICS_PWM: begin
                        if (active_phy_mask_i[5]) begin
                            fluidics_gate_reg <= frame_gate;
                            fluidics_pwm_a_o  <= frame_ch_a;
                            fluidics_pwm_b_o  <= frame_ch_b;
                            fluidics_pwm_c_o  <= frame_ch_c;
                        end
                    end
                    default: ;
                endcase
            end else if (pacer_idle_tick_i) begin
                xy2_gate_reg      <= 1'b0;
                piezo_gate_reg    <= 1'b0;
                fluidics_gate_reg <= 1'b0;
            end
        end
    end

endmodule : sc_actuator_demux
