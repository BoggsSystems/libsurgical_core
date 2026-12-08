// Synchronous Galvo Command FIFO (Default: 1024 x 64-bit frames)
// Supports simultaneous push/pop, synchronous flush, and head/tail counters.

module sc_galvo_fifo #(
    parameter int unsigned DEPTH = 1024,
    parameter int unsigned DATA_W = 64
) (
    input  logic              clk,
    input  logic              rst_n,

    input  logic              flush_i,
    input  logic              push_valid_i,
    input  logic [DATA_W-1:0] push_data_i,
    output logic              push_ready_o,

    input  logic              pop_ready_i,
    output logic              pop_valid_o,
    output logic [DATA_W-1:0] pop_data_o,

    output logic              empty_o,
    output logic              full_o,
    output logic [31:0]       head_count_o,
    output logic [31:0]       tail_count_o,
    output logic [31:0]       depth_o
);

    localparam int unsigned ADDR_W = $clog2(DEPTH);

    logic [DATA_W-1:0] mem [0:DEPTH-1];
    logic [ADDR_W-1:0] wr_ptr;
    logic [ADDR_W-1:0] rd_ptr;
    logic [ADDR_W:0]   count;

    logic do_push;
    logic do_pop;

    assign empty_o      = (count == '0);
    assign full_o       = (depth_o == DEPTH);
    assign push_ready_o = !full_o;
    assign pop_valid_o  = !empty_o;
    assign pop_data_o   = mem[rd_ptr];
    assign depth_o      = {{(32-ADDR_W-1){1'b0}}, count};

    assign do_push = push_valid_i && !full_o && !flush_i;
    assign do_pop  = pop_ready_i  && !empty_o && !flush_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr       <= '0;
            rd_ptr       <= '0;
            count        <= '0;
            head_count_o <= 32'd0;
            tail_count_o <= 32'd0;
        end else if (flush_i) begin
            wr_ptr <= '0;
            rd_ptr <= '0;
            count  <= '0;
        end else begin
            if (do_push) begin
                mem[wr_ptr]  <= push_data_i;
                wr_ptr       <= wr_ptr + 1'b1;
                head_count_o <= head_count_o + 32'd1;
            end
            if (do_pop) begin
                rd_ptr       <= rd_ptr + 1'b1;
                tail_count_o <= tail_count_o + 32'd1;
            end

            case ({do_push, do_pop})
                2'b10:   count <= count + 1'b1;
                2'b01:   count <= count - 1'b1;
                default: count <= count;
            endcase
        end
    end

endmodule : sc_galvo_fifo
