// PHY 2: Robotic Servo ISO 11898-1:2015 CAN-FD Serializer & 24V Fail-Safe Brake PHY
// Synthesizable bit-accurate ISO 11898-1 CAN-FD Base Frame (11-bit ID, DLC=8, 64-bit Data):
//   - SOF (0), 11-bit ID (11'h1A4 default / {8'h34, submode_i}), RRS(0), IDE(0), FDF(1),
//     res(0), BRS(1), ESI(0), DLC(4'h8), 64-bit Data Payload
//   - Dynamic 5-identical-bit stuffing across SOF..Data (counted mod 8)
//   - 3-bit Gray-coded Stuff Count + 1-bit Even Parity
//   - Genuine 17-bit CAN-FD CRC (x^17+x^16+x^14+x^13+x^11+x^6+x^4+x^3+x+1, poly 17'h1685B,
//     init 17'h10000) over stuffed SOF..Data + 4-bit Stuff Count
//   - 7 Fixed Stuff Bits (FSB0..FSB6) across Stuff Count & CRC-17
//   - Recessive CRC Delimiter (1), ACK Slot (1), ACK Delimiter (1), and 7-bit EOF (7'b1111111)
//   - Immediate (<10 ns) combinational recessive clamp, zero-velocity hold, and 24V brake drop on SAF-01 fault.

module sc_robot_canfd_phy
    import sc_pkg::*;
#(
    parameter int unsigned BIT_CYCLES      = 2,
    parameter int unsigned DATA_BIT_CYCLES = BIT_CYCLES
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

    localparam logic [16:0] CANFD_CRC17_POLY = 17'h1685B;
    localparam logic [16:0] CANFD_CRC17_INIT = 17'h10000;

    typedef enum logic [2:0] {
        ST_IDLE      = 3'd0,
        ST_HDR_DATA  = 3'd1,
        ST_FSB0      = 3'd2,
        ST_STUFF_CNT = 3'd3,
        ST_CRC_FIELD = 3'd4,
        ST_TAIL      = 3'd5,
        ST_EOF_DONE  = 3'd6
    } canfd_state_t;

    function automatic logic [16:0] crc17_step(input logic [16:0] c, input logic b);
        logic fb;
        begin
            fb         = b ^ c[16];
            crc17_step = {c[15:0], 1'b0} ^ (fb ? CANFD_CRC17_POLY : 17'h00000);
        end
    endfunction

    canfd_state_t state;
    logic         active;
    logic         cur_tx_bit;
    logic         brs_fast;
    logic [15:0]  clk_div;

    logic [85:0]  raw_frame;
    logic [6:0]   raw_idx;
    logic         run_val;
    logic [2:0]   run_len;
    logic [2:0]   stuff_cnt;
    logic [3:0]   sc_field;
    logic [16:0]  crc_reg;
    logic [22:0]  crc_tx_vec;
    logic [4:0]   sub_idx;

    logic [47:0]  latched_vel_reg;
    logic [47:0]  next_payload;
    logic [63:0]  next_data64;
    logic [10:0]  arb_id;
    logic [15:0]  active_bit_cycles;

    assign arb_id       = (submode_i == 3'd0) ? 11'h1A4 : {8'h34, submode_i};
    assign next_payload = (interlock_ok_i && arm_req_i && gate_i) ? {ch_a_i, ch_b_i, ch_c_i} : 48'd0;
    assign next_data64  = (interlock_ok_i && arm_req_i && gate_i)
                          ? {ch_a_i, ch_b_i, ch_c_i, 8'h00, 4'd0, 1'b1, submode_i}
                          : 64'd0;

    assign active_bit_cycles = brs_fast ? DATA_BIT_CYCLES[15:0] : BIT_CYCLES[15:0];

    assign busy_o                    = active;
    // Recessive idle = 1'b1; immediately clamps recessive (<10 ns) on fault/disarm
    assign canfd_tx_o                = (active && interlock_ok_i && arm_req_i) ? cur_tx_bit : 1'b1;
    assign robot_brake_release_24v_o = interlock_ok_i && arm_req_i;
    assign servo_velocity_cmd_o      = (interlock_ok_i && arm_req_i) ? latched_vel_reg : 48'd0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= ST_IDLE;
            active          <= 1'b0;
            cur_tx_bit      <= 1'b1;
            brs_fast        <= 1'b0;
            clk_div         <= 16'd0;
            raw_frame       <= 86'd0;
            raw_idx         <= 7'd0;
            run_val         <= 1'b1;
            run_len         <= 3'd0;
            stuff_cnt       <= 3'd0;
            sc_field        <= 4'd0;
            crc_reg         <= CANFD_CRC17_INIT;
            crc_tx_vec      <= {23{1'b1}};
            sub_idx         <= 5'd0;
            latched_vel_reg <= 48'd0;
        end else if (!interlock_ok_i || !arm_req_i) begin
            state           <= ST_IDLE;
            active          <= 1'b0;
            cur_tx_bit      <= 1'b1;
            brs_fast        <= 1'b0;
            clk_div         <= 16'd0;
            latched_vel_reg <= 48'd0; // Immediate zero-velocity hold
        end else begin
            if (start_i) begin
                // Frame layout [85:0]:
                // [85]    : SOF (0)
                // [84:74] : 11-bit Arbitration ID (11'h1A4 / {8'h34, submode_i})
                // [73]    : RRS (0)
                // [72]    : IDE (0)
                // [71]    : FDF (1)
                // [70]    : res (0)
                // [69]    : BRS (1)
                // [68]    : ESI (0)
                // [67:64] : DLC (4'h8 = 8 bytes)
                // [63:0]  : 64-bit Data Payload
                raw_frame       <= {1'b0, arb_id, 1'b0, 1'b0, 1'b1, 1'b0, 1'b1, 1'b0, 4'h8, next_data64};
                active          <= 1'b1;
                state           <= ST_HDR_DATA;
                cur_tx_bit      <= 1'b0; // SOF dominant bit
                brs_fast        <= 1'b0;
                clk_div         <= 16'd0;
                raw_idx         <= 7'd84;
                run_val         <= 1'b0;
                run_len         <= 3'd1;
                stuff_cnt       <= 3'd0;
                crc_reg         <= crc17_step(CANFD_CRC17_INIT, 1'b0);
                latched_vel_reg <= next_payload;
            end else begin
                if (idle_clear_i) begin
                    latched_vel_reg <= 48'd0;
                end

                if (active) begin
                    if (clk_div >= (active_bit_cycles - 16'd1)) begin
                        clk_div <= 16'd0;

                        case (state)
                            ST_HDR_DATA: begin
                                if (run_len == 3'd5) begin
                                    // Dynamic stuff bit of opposite polarity (counted & included in FD CRC-17)
                                    cur_tx_bit <= ~run_val;
                                    run_val    <= ~run_val;
                                    run_len    <= 3'd1;
                                    stuff_cnt  <= stuff_cnt + 3'd1;
                                    crc_reg    <= crc17_step(crc_reg, ~run_val);
                                end else begin
                                    logic tx_b;
                                    tx_b       = raw_frame[raw_idx];
                                    cur_tx_bit <= tx_b;
                                    if (tx_b == run_val) begin
                                        run_len <= run_len + 3'd1;
                                    end else begin
                                        run_val <= tx_b;
                                        run_len <= 3'd1;
                                    end
                                    crc_reg  <= crc17_step(crc_reg, tx_b);
                                    brs_fast <= (raw_idx <= 7'd68);
                                    if (raw_idx == 7'd0) begin
                                        state <= ST_FSB0;
                                    end else begin
                                        raw_idx <= raw_idx - 7'd1;
                                    end
                                end
                            end

                            ST_FSB0: begin
                                // Fixed stuff bit 0: inverse of last data bit (excluded from CRC-17)
                                logic [2:0] sc_gray;
                                sc_gray    = stuff_cnt ^ {1'b0, stuff_cnt[2:1]};
                                cur_tx_bit <= ~cur_tx_bit;
                                sc_field   <= {sc_gray, ^sc_gray};
                                sub_idx    <= 5'd3;
                                state      <= ST_STUFF_CNT;
                            end

                            ST_STUFF_CNT: begin
                                // 4-bit Gray-coded Stuff Count + Even Parity (included in CRC-17)
                                logic        b;
                                logic [16:0] next_crc;
                                b          = sc_field[sub_idx[1:0]];
                                next_crc   = crc17_step(crc_reg, b);
                                cur_tx_bit <= b;
                                crc_reg    <= next_crc;

                                if (sub_idx != 5'd0) begin
                                    sub_idx <= sub_idx - 5'd1;
                                end else begin
                                    // Assemble 23-bit fixed-stuffed CRC field (FSB1..FSB6 + CRC[16:0])
                                    crc_tx_vec <= {
                                        ~sc_field[0],
                                        next_crc[16:13],
                                        ~next_crc[13],
                                        next_crc[12:9],
                                        ~next_crc[9],
                                        next_crc[8:5],
                                        ~next_crc[5],
                                        next_crc[4:1],
                                        ~next_crc[1],
                                        next_crc[0],
                                        ~next_crc[0]
                                    };
                                    sub_idx <= 5'd22;
                                    state   <= ST_CRC_FIELD;
                                end
                            end

                            ST_CRC_FIELD: begin
                                cur_tx_bit <= crc_tx_vec[22];
                                crc_tx_vec <= {crc_tx_vec[21:0], 1'b1};
                                if (sub_idx != 5'd0) begin
                                    sub_idx <= sub_idx - 5'd1;
                                end else begin
                                    sub_idx <= 5'd9; // CRC Delim (1) + ACK Slot (1) + ACK Delim (1) + EOF (7)
                                    state   <= ST_TAIL;
                                end
                            end

                            ST_TAIL: begin
                                cur_tx_bit <= 1'b1;
                                if (sub_idx == 5'd9) begin
                                    brs_fast <= 1'b0; // Return to arbitration bit rate at CRC Delimiter
                                end
                                if (sub_idx != 5'd0) begin
                                    sub_idx <= sub_idx - 5'd1;
                                end else begin
                                    state <= ST_EOF_DONE;
                                end
                            end

                            ST_EOF_DONE: begin
                                cur_tx_bit <= 1'b1;
                                active     <= 1'b0;
                                state      <= ST_IDLE;
                            end

                            default: begin
                                cur_tx_bit <= 1'b1;
                                active     <= 1'b0;
                                state      <= ST_IDLE;
                            end
                        endcase
                    end else begin
                        clk_div <= clk_div + 16'd1;
                    end
                end
            end
        end
    end

endmodule : sc_robot_canfd_phy
