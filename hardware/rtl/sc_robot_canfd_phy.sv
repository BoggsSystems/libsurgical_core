// PHY 2: Robotic Servo CAN-FD Deterministic Framer & 24V Fail-Safe Brake PHY
// Frames {SOF(0), ID[10:0], ch_a[15:0], ch_b[15:0], ch_c[15:0], parity[2:0], EOF(1)} onto canfd_tx_o.
// Forces zero-velocity hold and drops robot_brake_release_24v_o combinatorially (<10 ns) on fault.

module sc_robot_canfd_phy
    import sc_pkg::*;
#(
    parameter int unsigned BIT_CYCLES = 2
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        start_i,
    input  logic        gate_i,
    input  logic [2:0]  submode_i,
    input  logic [15:0] ch_a_i,
    input  logic [15:0] ch_b_i,
    input  logic [15:0] ch_c_i,

    input  logic        arm_req_i,
    input  logic        interlock_ok_i,
    input  logic        idle_clear_i,

    output logic        busy_o,
    output logic        canfd_tx_o,
    output logic        robot_brake_release_24v_o,
    output logic [47:0] servo_velocity_cmd_o
);

    logic [63:0] tx_shift;
    logic [5:0]  bit_idx;
    logic [15:0] clk_div;
    logic        active;
    logic [47:0] latched_vel_reg;

    logic [47:0] next_payload;
    logic [2:0]  payload_parity;

    assign next_payload   = (interlock_ok_i && arm_req_i && gate_i) ? {ch_a_i, ch_b_i, ch_c_i} : 48'd0;
    assign payload_parity = {^next_payload[47:32], ^next_payload[31:16], ^next_payload[15:0]};

    assign busy_o                    = active;
    // CAN bus recessive idle = 1'b1; immediately returns recessive on fault
    assign canfd_tx_o                = (active && interlock_ok_i && arm_req_i) ? tx_shift[63] : 1'b1;
    assign robot_brake_release_24v_o = interlock_ok_i && arm_req_i;
    assign servo_velocity_cmd_o      = (interlock_ok_i && arm_req_i) ? latched_vel_reg : 48'd0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active          <= 1'b0;
            tx_shift        <= {64{1'b1}};
            bit_idx         <= 6'd0;
            clk_div         <= 16'd0;
            latched_vel_reg <= 48'd0;
        end else if (!interlock_ok_i || !arm_req_i) begin
            active          <= 1'b0;
            tx_shift        <= {64{1'b1}};
            latched_vel_reg <= 48'd0; // Immediate zero-velocity hold
        end else begin
            if (start_i) begin
                active          <= 1'b1;
                tx_shift        <= {1'b0, 8'h34, submode_i, next_payload, payload_parity, 1'b1};
                bit_idx         <= 6'd63;
                clk_div         <= 16'd0;
                latched_vel_reg <= next_payload;
            end else begin
                if (idle_clear_i) begin
                    latched_vel_reg <= 48'd0;
                end

                if (active) begin
                    if ({16'd0, clk_div} == (BIT_CYCLES - 1)) begin
                        clk_div <= 16'd0;
                        if (bit_idx == 6'd0) begin
                            active <= 1'b0;
                        end else begin
                            bit_idx  <= bit_idx - 6'd1;
                            tx_shift <= {tx_shift[62:0], 1'b1};
                        end
                    end else begin
                        clk_div <= clk_div + 16'd1;
                    end
                end
            end
        end
    end

endmodule : sc_robot_canfd_phy
