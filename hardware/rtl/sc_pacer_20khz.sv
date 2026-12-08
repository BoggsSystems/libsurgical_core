// 20 kHz (50 us) Deterministic Galvo Pacer & Telemetry Accumulator
// Pops 1 packed galvo frame per 50 us tick when armed and interlock is OK.

module sc_pacer_20khz
    import sc_pkg::*;
#(
    parameter int unsigned CYCLES_PER_FRAME = PACER_CYCLES
) (
    input  logic         clk,
    input  logic         rst_n,

    input  logic         arm_req_i,
    input  logic         interlock_ok_i,
    input  logic         laser_gate_allow_i,
    input  logic [31:0]  pacer_cycles_i,
    input  logic         underrun_check_en_i,
    input  logic         parity_err_suppress_i,

    // FIFO consumer port
    input  logic         fifo_valid_i,
    input  galvo_frame_t fifo_frame_i,
    output logic         fifo_pop_o,
    output logic         pacer_attempt_o,
    output logic         pacer_idle_tick_o,
    output logic         fifo_underrun_err_o,

    // XY2-100 PHY launch port
    output logic         xy2_start_o,
    output logic [2:0]   xy2_ctrl_o,
    output logic [15:0]  xy2_x_o,
    output logic [15:0]  xy2_y_o,

    // Real-time 1030 nm laser gate output
    output logic         laser_gate_o,
    output logic [15:0]  power_dac_o,

    // Telemetry
    output logic [31:0]  energy_delivered_uj_o,
    output logic [31:0]  vaporized_voxels_o
);

    logic [31:0] cycle_cnt;
    logic [31:0] active_cycles;
    logic        tick_20khz;
    logic        frame_gate_reg;

    assign active_cycles       = (pacer_cycles_i != 32'd0) ? pacer_cycles_i : CYCLES_PER_FRAME;
    assign tick_20khz          = (cycle_cnt >= (active_cycles - 32'd1));
    assign pacer_attempt_o     = tick_20khz && arm_req_i && fifo_valid_i;
    assign fifo_pop_o          = pacer_attempt_o && interlock_ok_i;
    assign pacer_idle_tick_o   = tick_20khz && arm_req_i && !fifo_valid_i;
    assign fifo_underrun_err_o = pacer_idle_tick_o && underrun_check_en_i;

    // Immediate hardware safety cutoff on laser_gate_o
    assign laser_gate_o = frame_gate_reg && laser_gate_allow_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cycle_cnt             <= 32'd0;
            xy2_start_o           <= 1'b0;
            xy2_ctrl_o            <= 3'b001;
            xy2_x_o               <= 16'd0;
            xy2_y_o               <= 16'd0;
            frame_gate_reg        <= 1'b0;
            power_dac_o           <= 16'd0;
            energy_delivered_uj_o <= 32'd0;
            vaporized_voxels_o    <= 32'd0;
        end else begin
            xy2_start_o <= 1'b0;

            if (tick_20khz) begin
                cycle_cnt <= 32'd0;
            end else begin
                cycle_cnt <= cycle_cnt + 32'd1;
            end

            if (!interlock_ok_i || !arm_req_i) begin
                frame_gate_reg <= 1'b0;
                power_dac_o    <= 16'd0;
            end else if (fifo_pop_o && !parity_err_suppress_i) begin
                xy2_start_o    <= 1'b1;
                xy2_ctrl_o     <= fifo_frame_i.xy2_ctrl;
                xy2_x_o        <= fifo_frame_i.x_counts;
                xy2_y_o        <= fifo_frame_i.y_counts;
                frame_gate_reg <= fifo_frame_i.laser_gate;
                power_dac_o    <= fifo_frame_i.power_dac;

                if (fifo_frame_i.laser_gate && laser_gate_allow_i) begin
                    energy_delivered_uj_o <= energy_delivered_uj_o + {16'd0, fifo_frame_i.power_dac};
                    vaporized_voxels_o    <= vaporized_voxels_o + 32'd1;
                end
            end else if (tick_20khz) begin
                // No frame available at tick: drop laser gate safely
                frame_gate_reg <= 1'b0;
            end
        end
    end

endmodule : sc_pacer_20khz
