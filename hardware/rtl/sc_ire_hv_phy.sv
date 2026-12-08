// PHY 4: Cardiac R-Wave Synchronized IRE High-Voltage Pulsed-Field Ablation PHY
// Gates ire_hv_pulse_o with actuation_allow_i && ecg_rwave_window_ok_i (<10 ns cutoff, 0 stray pulses).
// Raises ecg_window_err_o immediately if an active HV pulse is requested or active while !ecg_rwave_window_ok_i.

module sc_ire_hv_phy
    import sc_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // Loop-free pre-interlock attempt signal for zero-latency ECG veto detection
    input  logic        pulse_attempt_i,

    // Committed pop & parameters
    input  logic        start_i,
    input  logic        gate_i,
    input  logic [15:0] ch_a_i, // Electrode pair mask
    input  logic [15:0] ch_b_i, // Pulse duration in clock cycles (0 = hold for frame period)
    input  logic [15:0] ch_c_i, // High-voltage DAC setpoint

    input  logic        interlock_ok_i,
    input  logic        actuation_allow_i,
    input  logic        ecg_rwave_window_ok_i,
    input  logic        idle_clear_i,

    output logic        ire_hv_pulse_o,
    output logic [15:0] ire_electrode_mask_o,
    output logic [15:0] ire_hv_dac_o,
    output logic        ecg_window_err_o
);

    logic        pulse_active_reg;
    logic [15:0] pulse_rem_cnt;

    // Loop-free combinational ECG R-wave window fault detector
    assign ecg_window_err_o = (pulse_attempt_i || pulse_active_reg) && !ecg_rwave_window_ok_i;

    // Combinational gate guarantees 0 stray HV pulses outside R-wave window or on fault
    assign ire_hv_pulse_o   = pulse_active_reg && actuation_allow_i && ecg_rwave_window_ok_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pulse_active_reg     <= 1'b0;
            pulse_rem_cnt        <= 16'd0;
            ire_electrode_mask_o <= 16'd0;
            ire_hv_dac_o         <= 16'd0;
        end else if (!interlock_ok_i || !ecg_rwave_window_ok_i) begin
            pulse_active_reg <= 1'b0;
            pulse_rem_cnt    <= 16'd0;
            ire_hv_dac_o     <= 16'd0;
        end else if (start_i) begin
            ire_electrode_mask_o <= ch_a_i;
            if (gate_i && actuation_allow_i && ecg_rwave_window_ok_i) begin
                pulse_active_reg <= 1'b1;
                pulse_rem_cnt    <= ch_b_i;
                ire_hv_dac_o     <= ch_c_i;
            end else begin
                pulse_active_reg <= 1'b0;
                pulse_rem_cnt    <= 16'd0;
                ire_hv_dac_o     <= 16'd0;
            end
        end else begin
            if (idle_clear_i) begin
                pulse_active_reg <= 1'b0;
                pulse_rem_cnt    <= 16'd0;
            end else if (pulse_active_reg && (pulse_rem_cnt != 16'd0)) begin
                if (pulse_rem_cnt == 16'd1) begin
                    pulse_active_reg <= 1'b0;
                    pulse_rem_cnt    <= 16'd0;
                end else begin
                    pulse_rem_cnt <= pulse_rem_cnt - 16'd1;
                end
            end
        end
    end

endmodule : sc_ire_hv_phy
