// PHY 1: Phased-Array HIFU Deterministic 48-bit SPI Beamformer & RF Gate/Crowbar PHY
// Serializes {ch_a, ch_b, ch_c} MSB-first on hifu_spi_sclk_o / hifu_spi_mosi_o / hifu_spi_cs_n_o.
// Combinatorially gates hifu_rf_gate_o and hifu_crowbar_n_o with actuation_allow_i (<10 ns cutoff).

module sc_hifu_spi_phy
    import sc_pkg::*;
#(
    parameter int unsigned HALF_BIT_CYCLES = 2
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        start_i,
    input  logic        gate_i,
    input  logic [15:0] ch_a_i,
    input  logic [15:0] ch_b_i,
    input  logic [15:0] ch_c_i,

    input  logic        interlock_ok_i,
    input  logic        actuation_allow_i,
    input  logic        idle_clear_i,

    output logic        busy_o,
    output logic        hifu_spi_cs_n_o,
    output logic        hifu_spi_sclk_o,
    output logic        hifu_spi_mosi_o,
    output logic        hifu_rf_gate_o,
    output logic        hifu_crowbar_n_o
);

    logic [47:0] shift_reg;
    logic [5:0]  bit_idx;
    logic [15:0] clk_div;
    logic        sclk_phase;
    logic        active;
    logic        gate_reg;

    assign busy_o           = active;
    assign hifu_spi_cs_n_o  = (active && interlock_ok_i) ? 1'b0 : 1'b1;
    assign hifu_spi_sclk_o  = (active && interlock_ok_i) ? sclk_phase : 1'b0;
    assign hifu_spi_mosi_o  = (active && interlock_ok_i) ? shift_reg[47] : 1'b0;

    // Immediate (<10 ns) combinational RF gate blanking and active-low crowbar clamp
    assign hifu_rf_gate_o   = gate_reg && actuation_allow_i;
    assign hifu_crowbar_n_o = actuation_allow_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active     <= 1'b0;
            shift_reg  <= 48'd0;
            bit_idx    <= 6'd0;
            clk_div    <= 16'd0;
            sclk_phase <= 1'b0;
            gate_reg   <= 1'b0;
        end else if (!interlock_ok_i) begin
            active     <= 1'b0;
            sclk_phase <= 1'b0;
            gate_reg   <= 1'b0;
        end else begin
            if (start_i) begin
                active     <= 1'b1;
                shift_reg  <= {ch_a_i, ch_b_i, ch_c_i};
                bit_idx    <= 6'd47;
                clk_div    <= 16'd0;
                sclk_phase <= 1'b0;
                gate_reg   <= gate_i;
            end else begin
                if (idle_clear_i) begin
                    gate_reg <= 1'b0;
                end

                if (active) begin
                    if ({16'd0, clk_div} == (HALF_BIT_CYCLES - 1)) begin
                        clk_div <= 16'd0;
                        if (sclk_phase == 1'b0) begin
                            sclk_phase <= 1'b1; // Rising edge: MOSI valid
                        end else begin
                            sclk_phase <= 1'b0; // Falling edge: shift next bit
                            if (bit_idx == 6'd0) begin
                                active <= 1'b0;
                            end else begin
                                bit_idx   <= bit_idx - 6'd1;
                                shift_reg <= {shift_reg[46:0], 1'b0};
                            end
                        end
                    end else begin
                        clk_div <= clk_div + 16'd1;
                    end
                end
            end
        end
    end

endmodule : sc_hifu_spi_phy
