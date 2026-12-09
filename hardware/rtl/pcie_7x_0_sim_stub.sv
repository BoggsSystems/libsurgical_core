// =============================================================================
// SIMULATION-ONLY: Xilinx 7-Series Integrated Block for PCI Express (pcie_7x_0)
// behavioral endpoint model + minimal UNISIM primitive models.
//
//   *** NEVER add this file to Vivado synthesis (build_sc200_bitstream.tcl
//       explicitly excludes it). It only compiles when SC200_PCIE_SIM is defined
//       (Verilator VerilatorFPGABus / Icarus testbenches). ***
//
// Models the SC-200 REV 2.2 Artix-7 XC7A100T PCIe endpoint:
//   - PCIe Gen2 (5.0 GT/s, LnkSta CLS = 2) x1/x2/x4 (LINK_WIDTH, default x4),
//     100 MHz HCSL REFCLK, 64-bit AXI4-Stream TLP interface @ 125 MHz user_clk.
//   - Never trains to Gen3 (8.0 GT/s): LINK_SPEED_CODE is clamped to {1, 2}.
//   - user_reset_out / user_lnk_up sequencing after PERST# release.
//   - Root-Complex side request port (host -> EP: MWr / MRd TLPs) with
//     store-and-forward BAR0 address decode -> m_axis_rx_tuser[2] (BAR0 hit).
//     Requests missing BAR0 are dropped; a missing MRd returns an Unsupported
//     Request completion (Cpl, status 3'b001) exactly like the hard block.
//   - Endpoint completion port (EP -> host: CplD TLPs from s_axis_tx_*).
//   - MSI handshake (cfg_interrupt -> cfg_interrupt_rdy) with MSI counter.
//   - user_clk_out is driven by the testbench (sim_user_clk_i, 125 MHz) so the
//     125 MHz pcie_user_clk <-> 100 MHz sys_clk CDC in sc_pcie_axi_bridge is
//     exercised with truly asynchronous edges.
// =============================================================================
`ifdef SC200_PCIE_SIM

/* verilator lint_off DECLFILENAME */
module pcie_7x_0 #(
    parameter int unsigned LINK_WIDTH      = 4,            // x1 / x2 / x4
    parameter int unsigned LINK_SPEED_CODE = 2,            // 1 = 2.5 GT/s (Gen1), 2 = 5.0 GT/s (Gen2)
    parameter logic [31:0] BAR0_BASE       = 32'hF000_0000,
    parameter int unsigned BAR0_SIZE_LOG2  = 12,           // 4 KB BAR0
    parameter int unsigned RESET_CYCLES    = 32,
    parameter int unsigned TRAIN_CYCLES    = 48
) (
    // PCIe serial lanes (not modeled electrically)
    output logic [LINK_WIDTH-1:0] pci_exp_txp,
    output logic [LINK_WIDTH-1:0] pci_exp_txn,
    input  logic [LINK_WIDTH-1:0] pci_exp_rxp,
    input  logic [LINK_WIDTH-1:0] pci_exp_rxn,

    input  logic        sys_clk,        // 100 MHz HCSL REFCLK (IBUFDS_GTE2)
    input  logic        sys_rst_n,      // PERST#

    output logic        user_clk_out,
    output logic        user_reset_out,
    output logic        user_lnk_up,

    // TX: Endpoint -> Root Complex (completions)
    output logic        s_axis_tx_tready,
    input  logic [63:0] s_axis_tx_tdata,
    input  logic [7:0]  s_axis_tx_tkeep,
    input  logic [3:0]  s_axis_tx_tuser,
    input  logic        s_axis_tx_tlast,
    input  logic        s_axis_tx_tvalid,

    // RX: Root Complex -> Endpoint (requests)
    output logic [63:0] m_axis_rx_tdata,
    output logic [7:0]  m_axis_rx_tkeep,
    output logic        m_axis_rx_tlast,
    output logic        m_axis_rx_tvalid,
    input  logic        m_axis_rx_tready,
    output logic [21:0] m_axis_rx_tuser,

    // Configuration / interrupt interface
    input  logic        cfg_interrupt,
    output logic        cfg_interrupt_rdy,
    input  logic        cfg_interrupt_assert,
    input  logic [7:0]  cfg_interrupt_di,
    output logic [7:0]  cfg_interrupt_do,
    output logic [2:0]  cfg_interrupt_mmenable,
    output logic        cfg_interrupt_msienable,
    output logic        cfg_interrupt_msixenable,
    output logic        cfg_interrupt_msixfm,
    input  logic        cfg_interrupt_stat,
    input  logic [4:0]  cfg_pciecap_interrupt_msgnum,
    output logic [7:0]  cfg_bus_number,
    output logic [4:0]  cfg_device_number,
    output logic [2:0]  cfg_function_number,

    // ---- Simulation-only Root-Complex / observation ports ----
    input  logic        sim_user_clk_i,      // 125 MHz from testbench
    input  logic [63:0] sim_rc_req_tdata,
    input  logic [7:0]  sim_rc_req_tkeep,
    input  logic        sim_rc_req_tlast,
    input  logic        sim_rc_req_tvalid,
    output logic        sim_rc_req_tready,
    output logic [63:0] sim_rc_cpl_tdata,
    output logic [7:0]  sim_rc_cpl_tkeep,
    output logic        sim_rc_cpl_tlast,
    output logic        sim_rc_cpl_tvalid,
    input  logic        sim_rc_cpl_tready,
    output logic        sim_ep_idle_o,       // no TLP buffered/in flight inside the EP
    output logic [3:0]  sim_lnksta_cls_o,    // PCI_EXP_LNKSTA_CLS (2 = 5.0 GT/s)
    output logic [5:0]  sim_lnksta_nlw_o,    // PCI_EXP_LNKSTA_NLW (negotiated width)
    output logic [31:0] sim_msi_count_o,
    output logic [31:0] sim_ur_count_o       // Unsupported Requests (BAR miss)
);

    // Elaboration-time contract checks (SC-200 REV 2.2)
    initial begin
        if (!((LINK_WIDTH == 1) || (LINK_WIDTH == 2) || (LINK_WIDTH == 4))) begin
            $error("pcie_7x_0 sim: LINK_WIDTH must be 1, 2 or 4 (got %0d)", LINK_WIDTH);
        end
        if (!((LINK_SPEED_CODE == 1) || (LINK_SPEED_CODE == 2))) begin
            $error("pcie_7x_0 sim: SC-200 REV 2.2 is Gen2 (5.0 GT/s) max - no Gen3 8.0 GT/s");
        end
    end

    assign user_clk_out = sim_user_clk_i;

    // Serial lanes idle (electrical layer is IRON-BIRD-VERIFY on real silicon)
    assign pci_exp_txp = '0;
    assign pci_exp_txn = '1;
    logic unused_lanes;
    assign unused_lanes = ^{pci_exp_rxp, pci_exp_rxn, sys_clk, s_axis_tx_tuser, s_axis_tx_tkeep,
                            cfg_interrupt_assert, cfg_interrupt_di, cfg_interrupt_stat,
                            cfg_pciecap_interrupt_msgnum, sim_rc_req_tkeep};

    // Completer ID 01:00.0
    assign cfg_bus_number      = 8'h01;
    assign cfg_device_number   = 5'd0;
    assign cfg_function_number = 3'd0;
    assign cfg_interrupt_do         = 8'h00;
    assign cfg_interrupt_mmenable   = 3'b000;
    assign cfg_interrupt_msienable  = 1'b1;
    assign cfg_interrupt_msixenable = 1'b0;
    assign cfg_interrupt_msixfm     = 1'b0;

    // ------------------------------------------------------------------
    // Reset + LTSSM-lite link training (Detect -> Polling -> Config -> L0)
    // ------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) logic [1:0] perst_sync;
    logic [7:0] rst_cnt;
    logic [7:0] train_cnt;

    always_ff @(posedge user_clk_out or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            perst_sync     <= 2'b00;
            rst_cnt        <= 8'd0;
            train_cnt      <= 8'd0;
            user_reset_out <= 1'b1;
            user_lnk_up    <= 1'b0;
        end else begin
            perst_sync <= {perst_sync[0], 1'b1};
            if (perst_sync[1]) begin
                if (rst_cnt != RESET_CYCLES[7:0]) begin
                    rst_cnt <= rst_cnt + 8'd1;
                end else begin
                    user_reset_out <= 1'b0;
                    if (train_cnt != TRAIN_CYCLES[7:0]) begin
                        train_cnt <= train_cnt + 8'd1;
                    end else begin
                        user_lnk_up <= 1'b1;
                    end
                end
            end
        end
    end

    assign sim_lnksta_cls_o = user_lnk_up ? LINK_SPEED_CODE[3:0] : 4'd0;
    assign sim_lnksta_nlw_o = user_lnk_up ? LINK_WIDTH[5:0]      : 6'd0;

    // ------------------------------------------------------------------
    // RX path: store-and-forward TLP buffer (up to 4 beats) + BAR0 decode
    // ------------------------------------------------------------------
    typedef enum logic [1:0] { RQ_COLLECT, RQ_DECODE, RQ_FORWARD, RQ_UR_CPL } rq_state_t;
    rq_state_t   rq_state;
    logic [63:0] rq_beat  [4];
    logic [7:0]  rq_keep  [4];
    logic [2:0]  rq_count;
    logic [2:0]  rq_fwd_idx;
    logic        rq_bar0_hit;
    logic [1:0]  ur_beat;

    logic [1:0]  hdr_fmt;
    logic [4:0]  hdr_type;
    logic [31:0] hdr_addr;
    assign hdr_fmt  = rq_beat[0][30:29];
    assign hdr_type = rq_beat[0][28:24];
    // 3DW header: DW2 = beat1[31:0]; 4DW header: {DW2, DW3} = {hi, lo} -> use DW3 (beat1[63:32])
    assign hdr_addr = hdr_fmt[0] ? rq_beat[1][63:32] : rq_beat[1][31:0];

    assign sim_rc_req_tready = user_lnk_up && (rq_state == RQ_COLLECT) && (rq_count < 3'd4);

    assign m_axis_rx_tvalid = (rq_state == RQ_FORWARD);
    assign m_axis_rx_tdata  = rq_beat[rq_fwd_idx[1:0]];
    assign m_axis_rx_tkeep  = rq_keep[rq_fwd_idx[1:0]];
    assign m_axis_rx_tlast  = (rq_fwd_idx == (rq_count - 3'd1));
    // tuser[2] = BAR0 hit (PG054 rx_bar_hit[0]); tuser[1] = ecrc err; tuser[0] = rsvd
    assign m_axis_rx_tuser  = {19'd0, rq_bar0_hit, 2'b00};

    // TX path arbitration: EP completions (bridge) vs. UR completions (this model)
    logic ur_active;
    assign ur_active = (rq_state == RQ_UR_CPL);

    always_ff @(posedge user_clk_out or posedge user_reset_out) begin
        if (user_reset_out) begin
            rq_state       <= RQ_COLLECT;
            rq_count       <= 3'd0;
            rq_fwd_idx     <= 3'd0;
            rq_bar0_hit    <= 1'b0;
            ur_beat        <= 2'd0;
            sim_ur_count_o <= 32'd0;
            for (int b = 0; b < 4; b++) begin
                rq_beat[b] <= 64'd0;
                rq_keep[b] <= 8'd0;
            end
        end else begin
            case (rq_state)
                RQ_COLLECT: begin
                    if (sim_rc_req_tvalid && sim_rc_req_tready) begin
                        rq_beat[rq_count[1:0]] <= sim_rc_req_tdata;
                        rq_keep[rq_count[1:0]] <= sim_rc_req_tkeep;
                        rq_count               <= rq_count + 3'd1;
                        if (sim_rc_req_tlast) begin
                            rq_state <= RQ_DECODE;
                        end
                    end
                end
                RQ_DECODE: begin
                    // Memory request (Type 00000) hitting the BAR0 aperture
                    rq_bar0_hit <= (hdr_type == 5'b00000) &&
                                   (hdr_addr[31:BAR0_SIZE_LOG2] == BAR0_BASE[31:BAR0_SIZE_LOG2]);
                    rq_fwd_idx  <= 3'd0;
                    if ((hdr_type == 5'b00000) &&
                        (hdr_addr[31:BAR0_SIZE_LOG2] == BAR0_BASE[31:BAR0_SIZE_LOG2])) begin
                        rq_state <= RQ_FORWARD;
                    end else if ((hdr_type == 5'b00000) && !hdr_fmt[1]) begin
                        // Non-posted MRd missing every BAR -> UR completion
                        sim_ur_count_o <= sim_ur_count_o + 32'd1;
                        ur_beat        <= 2'd0;
                        rq_state       <= RQ_UR_CPL;
                    end else begin
                        // Posted MWr miss (or unsupported type): silently dropped
                        sim_ur_count_o <= sim_ur_count_o + 32'd1;
                        rq_count       <= 3'd0;
                        rq_state       <= RQ_COLLECT;
                    end
                end
                RQ_FORWARD: begin
                    if (m_axis_rx_tready) begin
                        if (m_axis_rx_tlast) begin
                            rq_count <= 3'd0;
                            rq_state <= RQ_COLLECT;
                        end else begin
                            rq_fwd_idx <= rq_fwd_idx + 3'd1;
                        end
                    end
                end
                RQ_UR_CPL: begin
                    if (sim_rc_cpl_tready && !s_axis_tx_tvalid) begin
                        if (ur_beat == 2'd1) begin
                            rq_count <= 3'd0;
                            rq_state <= RQ_COLLECT;
                        end
                        ur_beat <= ur_beat + 2'd1;
                    end
                end
                default: rq_state <= RQ_COLLECT;
            endcase
        end
    end

    // Unsupported Request completion (Cpl without data, 3DW, status UR = 3'b001)
    logic [63:0] ur_tdata;
    always_comb begin
        if (ur_beat == 2'd0) begin
            ur_tdata = {
                cfg_bus_number, cfg_device_number, cfg_function_number, 3'b001, 1'b0, 12'd4,
                1'b0, 2'b00, 5'b01010, 1'b0, rq_beat[0][22:20], 4'b0000, 1'b0, 1'b0, rq_beat[0][13:12], 2'b00, 10'd0
            };
        end else begin
            ur_tdata = {32'd0, rq_beat[0][63:48], rq_beat[0][47:40], 1'b0, hdr_addr[6:0]};
        end
    end

    assign s_axis_tx_tready = user_lnk_up && sim_rc_cpl_tready && !ur_active;
    assign sim_rc_cpl_tvalid = ur_active ? 1'b1 : (s_axis_tx_tvalid && user_lnk_up);
    assign sim_rc_cpl_tdata  = ur_active ? ur_tdata : s_axis_tx_tdata;
    assign sim_rc_cpl_tkeep  = ur_active ? ((ur_beat == 2'd0) ? 8'hFF : 8'h0F) : s_axis_tx_tkeep;
    assign sim_rc_cpl_tlast  = ur_active ? (ur_beat == 2'd1) : s_axis_tx_tlast;

    assign sim_ep_idle_o = user_lnk_up && (rq_state == RQ_COLLECT) && (rq_count == 3'd0) &&
                           m_axis_rx_tready && !s_axis_tx_tvalid;

    // ------------------------------------------------------------------
    // MSI handshake: cfg_interrupt held until cfg_interrupt_rdy (2-cycle latency)
    // ------------------------------------------------------------------
    logic [1:0] msi_lat;
    always_ff @(posedge user_clk_out or posedge user_reset_out) begin
        if (user_reset_out) begin
            msi_lat           <= 2'd0;
            cfg_interrupt_rdy <= 1'b0;
            sim_msi_count_o   <= 32'd0;
        end else begin
            cfg_interrupt_rdy <= 1'b0;
            if (cfg_interrupt && !cfg_interrupt_rdy) begin
                if (msi_lat == 2'd2) begin
                    cfg_interrupt_rdy <= 1'b1;
                    sim_msi_count_o   <= sim_msi_count_o + 32'd1;
                    msi_lat           <= 2'd0;
                end else begin
                    msi_lat <= msi_lat + 2'd1;
                end
            end else begin
                msi_lat <= 2'd0;
            end
        end
    end

endmodule : pcie_7x_0

// ---------------------------------------------------------------------------
// Minimal UNISIM behavioral models (simulation only)
// ---------------------------------------------------------------------------
module IBUFDS (input logic I, input logic IB, output logic O);
    logic unused_ib;
    assign unused_ib = IB;
    assign O = I;
endmodule

module IBUF (input logic I, output logic O);
    assign O = I;
endmodule

module BUFG (input logic I, output logic O);
    assign O = I;
endmodule

module OBUFDS (input logic I, output logic O, output logic OB);
    assign O  = I;
    assign OB = ~I;
endmodule

module IBUFDS_GTE2 (output logic O, output logic ODIV2, input logic CEB, input logic I, input logic IB);
    logic unused_in;
    assign unused_in = IB ^ CEB;
    assign O     = I;
    assign ODIV2 = I;
endmodule
/* verilator lint_on DECLFILENAME */

`endif // SC200_PCIE_SIM
