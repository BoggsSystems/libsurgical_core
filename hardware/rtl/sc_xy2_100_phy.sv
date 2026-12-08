// XY2-100 2 MHz Differential Serial PHY (GLV-01)
// Transmits 20-bit frames MSB-first: {ctrl[2:0], data[15:0], even_parity}
// SYNC is high for bits 19..1 and low for bit 0 (parity bit).
// Also samples encoder/galvo error feedback from RX.

module sc_xy2_100_phy
    import sc_pkg::*;
#(
    parameter int unsigned HALF_BIT_CYCLES = XY2_HALF_BIT_CYCLES
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        start_i,
    input  logic [2:0]  ctrl_i,
    input  logic [15:0] x_data_i,
    input  logic [15:0] y_data_i,

    output logic        busy_o,
    output logic        sendclk_o,
    output logic        sync_o,
    output logic        chx_o,
    output logic        chy_o,

    // Differential status return from galvo driver
    input  logic        status_rx_i,
    output logic        galvo_err_o
);

    logic [19:0] shift_x;
    logic [19:0] shift_y;
    logic [4:0]  bit_idx;      // 19 down to 0
    logic [15:0] clk_div;
    logic        clk_phase;    // 1 = SENDCLK high, 0 = SENDCLK low
    logic        active;

    // Even parity over {ctrl, data} (19 bits)
    logic x_parity;
    logic y_parity;
    assign x_parity = ^{ctrl_i, x_data_i};
    assign y_parity = ^{ctrl_i, y_data_i};

    assign busy_o      = active;
    assign sendclk_o   = active ? clk_phase : 1'b0;
    assign sync_o      = active ? (bit_idx != 5'd0) : 1'b0;
    assign chx_o       = active ? shift_x[19] : 1'b0;
    assign chy_o       = active ? shift_y[19] : 1'b0;
    assign galvo_err_o = status_rx_i; // Active-high fault from GLV-01

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active    <= 1'b0;
            shift_x   <= 20'd0;
            shift_y   <= 20'd0;
            bit_idx   <= 5'd0;
            clk_div   <= 16'd0;
            clk_phase <= 1'b0;
        end else if (!active) begin
            if (start_i) begin
                active    <= 1'b1;
                shift_x   <= {ctrl_i, x_data_i, x_parity};
                shift_y   <= {ctrl_i, y_data_i, y_parity};
                bit_idx   <= 5'd19;
                clk_div   <= 16'd0;
                clk_phase <= 1'b1; // Launch MSB with rising SENDCLK
            end
        end else begin
            if ({16'd0, clk_div} == HALF_BIT_CYCLES - 1) begin
                clk_div <= 16'd0;
                if (clk_phase == 1'b1) begin
                    // Falling edge of SENDCLK
                    clk_phase <= 1'b0;
                end else begin
                    // Advance to next bit on next rising edge
                    if (bit_idx == 5'd0) begin
                        active    <= 1'b0;
                        clk_phase <= 1'b0;
                    end else begin
                        bit_idx   <= bit_idx - 5'd1;
                        shift_x   <= {shift_x[18:0], 1'b0};
                        shift_y   <= {shift_y[18:0], 1'b0};
                        clk_phase <= 1'b1;
                    end
                end
            end else begin
                clk_div <= clk_div + 16'd1;
            end
        end
    end

endmodule : sc_xy2_100_phy
