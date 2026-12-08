// Xilinx 7-Series Artix-7 (XC7A100T) PCIe Endpoint BAR0 TLP-to-AXI4-Lite Bridge
// Interfaces Xilinx pcie_7x 64-bit AXI4-Stream TLP (125 MHz user_clk) to
// SurgicalCore 100 MHz sc_fpga_top AXI4-Lite BAR0 slave:
//   - Decodes 32-bit Memory Write (MWr: Fmt=2'b10, Type=5'b00000, Len=1 DW)
//     and 32-bit Memory Read  (MRd: Fmt=2'b00, Type=5'b00000, Len=1 DW) hitting BAR0
//   - Generates 2-beat PCIe Completion with Data (CplD: Fmt=2'b10, Type=5'b01010)
//     returning Requester ID, Tag, Lower Address, Completer ID, and 32-bit BAR0 data
//   - Gray-coded 2-bit dual-clock CDC req/ack handshake (125 MHz pcie_clk <-> 100 MHz sys_clk)
//     with (* ASYNC_REG = "TRUE" *) synchronizers
//   - Fast (<10 ns @ 125 MHz) synchronous PCIe MSI interrupt assertion on rising edge
//     of saf01_fault_latched_i with cfg_interrupt / cfg_interrupt_rdy handshake.

module sc_pcie_axi_bridge #(
    parameter bit BYTE_SWAP_DATA_P = 1'b0
) (
    // 125 MHz Xilinx pcie_7x User Clock Domain
    input  logic        pcie_clk,
    input  logic        pcie_rst_n,
    input  logic [15:0] cfg_completer_id_i,

    // pcie_7x Receive AXI4-Stream (TLPs from Host Root Complex -> Endpoint)
    input  logic [63:0] m_axis_rx_tdata,
    input  logic [7:0]  m_axis_rx_tkeep,
    input  logic        m_axis_rx_tlast,
    input  logic        m_axis_rx_tvalid,
    output logic        m_axis_rx_tready,
    input  logic [21:0] m_axis_rx_tuser, // [2]: BAR0 hit (pcie_7x PG054)

    // pcie_7x Transmit AXI4-Stream (CplD TLPs from Endpoint -> Host Root Complex)
    output logic [63:0] s_axis_tx_tdata,
    output logic [7:0]  s_axis_tx_tkeep,
    output logic        s_axis_tx_tlast,
    output logic        s_axis_tx_tvalid,
    input  logic        s_axis_tx_tready,
    output logic [3:0]  s_axis_tx_tuser,

    // pcie_7x Legacy/MSI Configuration Interrupt Interface (125 MHz pcie_clk)
    output logic        cfg_interrupt_o,
    input  logic        cfg_interrupt_rdy_i,
    output logic [7:0]  cfg_interrupt_di_o,

    // 100 MHz SurgicalCore Real-Time Clock Domain
    input  logic        sys_clk,
    input  logic        sys_rst_n,
    input  logic        saf01_fault_latched_i,

    // AXI4-Lite Master -> sc_fpga_top BAR0 Slave (100 MHz sys_clk)
    output logic [11:0] m_axi_awaddr,
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [31:0] m_axi_wdata,
    output logic [3:0]  m_axi_wstrb,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,

    output logic [11:0] m_axi_araddr,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready
);

    function automatic logic [31:0] opt_bswap32(input logic [31:0] d);
        begin
            if (BYTE_SWAP_DATA_P) begin
                opt_bswap32 = {d[7:0], d[15:8], d[23:16], d[31:24]};
            end else begin
                opt_bswap32 = d;
            end
        end
    endfunction

    function automatic logic [1:0] bin2gray2(input logic [1:0] b);
        begin
            bin2gray2 = b ^ {1'b0, b[1]};
        end
    endfunction

    // =========================================================================
    // 1. Fast (<10 ns @ 125 MHz = 8.0 ns period) SAF-01 Fault MSI Generator
    // =========================================================================
    (* ASYNC_REG = "TRUE" *) logic fault_cdc_q1;
    (* ASYNC_REG = "TRUE" *) logic fault_cdc_q2;
    logic msi_sent_for_fault;

    assign cfg_interrupt_di_o = 8'h00; // MSI Vector 0: SAF-01 Critical Interlock Trip
    assign cfg_interrupt_o    = fault_cdc_q1 && !msi_sent_for_fault;
    assign s_axis_tx_tuser    = 4'b0000;

    always_ff @(posedge pcie_clk or negedge pcie_rst_n) begin
        if (!pcie_rst_n) begin
            fault_cdc_q1       <= 1'b0;
            fault_cdc_q2       <= 1'b0;
            msi_sent_for_fault <= 1'b0;
        end else begin
            fault_cdc_q1 <= saf01_fault_latched_i;
            fault_cdc_q2 <= fault_cdc_q1;

            if (cfg_interrupt_o && cfg_interrupt_rdy_i) begin
                msi_sent_for_fault <= 1'b1;
            end else if (!fault_cdc_q1 && !fault_cdc_q2) begin
                msi_sent_for_fault <= 1'b0;
            end
        end
    end

    // =========================================================================
    // 2. PCIe 125 MHz TLP Completer FSM & Gray-Coded CDC Request Producer
    // =========================================================================
    typedef enum logic [2:0] {
        PCIE_RX_DW0_DW1 = 3'd0,
        PCIE_RX_DW2_DW3 = 3'd1,
        PCIE_RX_DRAIN   = 3'd2,
        PCIE_CDC_WAIT   = 3'd3,
        PCIE_TX_CPLD_B0 = 3'd4,
        PCIE_TX_CPLD_B1 = 3'd5
    } pcie_state_t;

    pcie_state_t pcie_state;

    // Latched TLP Header Metadata
    logic        req_is_write;
    logic [2:0]  req_tc;
    logic [1:0]  req_attr;
    logic [9:0]  req_len_dw;
    logic [15:0] req_requester_id;
    logic [7:0]  req_tag;
    logic [3:0]  req_first_be;
    logic [6:0]  req_lower_addr;

    // CDC Payload Registers (pcie_clk -> sys_clk, stable while req_gray != ack_gray)
    logic        cdc_req_write;
    logic [11:0] cdc_req_addr;
    logic [31:0] cdc_req_wdata;
    logic [3:0]  cdc_req_wstrb;

    logic [1:0]  req_bin;
    logic [1:0]  req_gray;

    // Synchronized Ack Gray Pointer & Read Data (sys_clk -> pcie_clk)
    logic [1:0] ack_gray_sys;
    (* ASYNC_REG = "TRUE" *) logic [1:0] ack_gray_p_meta;
    (* ASYNC_REG = "TRUE" *) logic [1:0] ack_gray_p_sync;
    logic [31:0] cdc_resp_rdata_sys;
    logic [1:0]  cdc_resp_status_sys;
    logic [31:0] latched_cpl_rdata;

    assign m_axis_rx_tready = (pcie_state == PCIE_RX_DW0_DW1) ||
                              (pcie_state == PCIE_RX_DW2_DW3) ||
                              (pcie_state == PCIE_RX_DRAIN);

    always_ff @(posedge pcie_clk or negedge pcie_rst_n) begin
        if (!pcie_rst_n) begin
            pcie_state        <= PCIE_RX_DW0_DW1;
            req_is_write      <= 1'b0;
            req_tc            <= 3'd0;
            req_attr          <= 2'd0;
            req_len_dw        <= 10'd0;
            req_requester_id  <= 16'd0;
            req_tag           <= 8'd0;
            req_first_be      <= 4'hF;
            req_lower_addr    <= 7'd0;
            cdc_req_write     <= 1'b0;
            cdc_req_addr      <= 12'd0;
            cdc_req_wdata     <= 32'd0;
            cdc_req_wstrb     <= 4'hF;
            req_bin           <= 2'd0;
            req_gray          <= 2'b00;
            ack_gray_p_meta   <= 2'b00;
            ack_gray_p_sync   <= 2'b00;
            latched_cpl_rdata <= 32'd0;
            s_axis_tx_tdata   <= 64'd0;
            s_axis_tx_tkeep   <= 8'h00;
            s_axis_tx_tlast   <= 1'b0;
            s_axis_tx_tvalid  <= 1'b0;
        end else begin
            ack_gray_p_meta <= ack_gray_sys;
            ack_gray_p_sync <= ack_gray_p_meta;

            case (pcie_state)
                PCIE_RX_DW0_DW1: begin
                    s_axis_tx_tvalid <= 1'b0;
                    if (m_axis_rx_tvalid && m_axis_rx_tready) begin
                        logic [1:0] fmt;
                        logic [4:0] tlp_type;
                        logic [9:0] length_dw;
                        logic       bar0_hit;

                        fmt       = m_axis_rx_tdata[30:29];
                        tlp_type  = m_axis_rx_tdata[28:24];
                        length_dw = m_axis_rx_tdata[9:0];
                        // Accept explicit BAR0 hit bit [2] or default BAR0 when tuser == 0
                        bar0_hit  = m_axis_rx_tuser[2] || (m_axis_rx_tuser[9:2] == 8'd0);

                        req_tc           <= m_axis_rx_tdata[22:20];
                        req_attr         <= m_axis_rx_tdata[13:12];
                        req_len_dw       <= length_dw;
                        req_requester_id <= m_axis_rx_tdata[63:48];
                        req_tag          <= m_axis_rx_tdata[47:40];
                        req_first_be     <= m_axis_rx_tdata[35:32];

                        // 3DW Memory Read (Fmt=00, Type=00000) or 3DW Memory Write (Fmt=10, Type=00000)
                        if (!m_axis_rx_tlast && bar0_hit && (tlp_type == 5'b00000) &&
                            (length_dw == 10'd1) && ((fmt == 2'b00) || (fmt == 2'b10))) begin
                            req_is_write <= (fmt == 2'b10);
                            pcie_state   <= PCIE_RX_DW2_DW3;
                        end else if (!m_axis_rx_tlast) begin
                            pcie_state <= PCIE_RX_DRAIN;
                        end
                    end
                end

                PCIE_RX_DW2_DW3: begin
                    if (m_axis_rx_tvalid && m_axis_rx_tready) begin
                        logic [1:0] next_bin;
                        next_bin = req_bin + 2'd1;

                        // DW2 [31:0] = 32-bit BAR0 Byte Address; DW3 [63:32] = Write Data
                        cdc_req_write  <= req_is_write;
                        cdc_req_addr   <= {m_axis_rx_tdata[11:2], 2'b00};
                        cdc_req_wdata  <= opt_bswap32(m_axis_rx_tdata[63:32]);
                        cdc_req_wstrb  <= req_first_be;
                        req_lower_addr <= {m_axis_rx_tdata[6:2], 2'b00};

                        if (m_axis_rx_tlast && (!req_is_write || m_axis_rx_tkeep[7:4] == 4'hF)) begin
                            req_bin    <= next_bin;
                            req_gray   <= bin2gray2(next_bin);
                            pcie_state <= PCIE_CDC_WAIT;
                        end else begin
                            pcie_state <= m_axis_rx_tlast ? PCIE_RX_DW0_DW1 : PCIE_RX_DRAIN;
                        end
                    end
                end

                PCIE_RX_DRAIN: begin
                    if (m_axis_rx_tvalid && m_axis_rx_tlast) begin
                        pcie_state <= PCIE_RX_DW0_DW1;
                    end
                end

                PCIE_CDC_WAIT: begin
                    if (ack_gray_p_sync == req_gray) begin
                        if (req_is_write) begin
                            // Posted MWr complete
                            pcie_state <= PCIE_RX_DW0_DW1;
                        end else begin
                            // Issue 2-beat PCIe CplD TLP (Beat 0 = {DW1, DW0})
                            latched_cpl_rdata <= opt_bswap32(cdc_resp_rdata_sys);
                            s_axis_tx_tdata   <= {
                                // DW1 [63:32]: CompleterID[15:0], ComplStatus=3'b000(SC), BCM=0, ByteCount=12'd4
                                cfg_completer_id_i, 3'b000, 1'b0, 12'd4,
                                // DW0 [31:0]: R=0, Fmt=2'b10(3DW+Data), Type=5'b01010(CplD), TC, Attr, Len=10'd1
                                1'b0, 2'b10, 5'b01010, 1'b0, req_tc, 4'b0000, 1'b0, 1'b0, req_attr, 2'b00, 10'd1
                            };
                            s_axis_tx_tkeep  <= 8'hFF;
                            s_axis_tx_tlast  <= 1'b0;
                            s_axis_tx_tvalid <= 1'b1;
                            pcie_state       <= PCIE_TX_CPLD_B0;
                        end
                    end
                end

                PCIE_TX_CPLD_B0: begin
                    if (s_axis_tx_tvalid && s_axis_tx_tready) begin
                        // Beat 1 = {DW3 (32-bit Read Data), DW2 (RequesterID, Tag, 0, LowerAddr)}
                        s_axis_tx_tdata  <= {
                            latched_cpl_rdata,
                            req_requester_id, req_tag, 1'b0, req_lower_addr
                        };
                        s_axis_tx_tkeep  <= 8'hFF;
                        s_axis_tx_tlast  <= 1'b1;
                        s_axis_tx_tvalid <= 1'b1;
                        pcie_state       <= PCIE_TX_CPLD_B1;
                    end
                end

                PCIE_TX_CPLD_B1: begin
                    if (s_axis_tx_tvalid && s_axis_tx_tready) begin
                        s_axis_tx_tvalid <= 1'b0;
                        s_axis_tx_tlast  <= 1'b0;
                        s_axis_tx_tkeep  <= 8'h00;
                        pcie_state       <= PCIE_RX_DW0_DW1;
                    end
                end

                default: pcie_state <= PCIE_RX_DW0_DW1;
            endcase
        end
    end

    // =========================================================================
    // 3. 100 MHz sys_clk CDC Consumer & AXI4-Lite Master Controller
    // =========================================================================
    typedef enum logic [1:0] {
        AXI_IDLE      = 2'd0,
        AXI_WRITE_ACK = 2'd1,
        AXI_READ_ACK  = 2'd2
    } axi_m_state_t;

    axi_m_state_t axi_state;
    (* ASYNC_REG = "TRUE" *) logic [1:0] req_gray_s_meta;
    (* ASYNC_REG = "TRUE" *) logic [1:0] req_gray_s_sync;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            axi_state           <= AXI_IDLE;
            req_gray_s_meta     <= 2'b00;
            req_gray_s_sync     <= 2'b00;
            ack_gray_sys        <= 2'b00;
            cdc_resp_rdata_sys  <= 32'd0;
            cdc_resp_status_sys <= 2'b00;

            m_axi_awaddr        <= 12'd0;
            m_axi_awvalid       <= 1'b0;
            m_axi_wdata         <= 32'd0;
            m_axi_wstrb         <= 4'hF;
            m_axi_wvalid        <= 1'b0;
            m_axi_bready        <= 1'b0;
            m_axi_araddr        <= 12'd0;
            m_axi_arvalid       <= 1'b0;
            m_axi_rready        <= 1'b0;
        end else begin
            req_gray_s_meta <= req_gray;
            req_gray_s_sync <= req_gray_s_meta;

            case (axi_state)
                AXI_IDLE: begin
                    if (req_gray_s_sync != ack_gray_sys) begin
                        if (cdc_req_write) begin
                            m_axi_awaddr  <= cdc_req_addr;
                            m_axi_awvalid <= 1'b1;
                            m_axi_wdata   <= cdc_req_wdata;
                            m_axi_wstrb   <= cdc_req_wstrb;
                            m_axi_wvalid  <= 1'b1;
                            m_axi_bready  <= 1'b1;
                            axi_state     <= AXI_WRITE_ACK;
                        end else begin
                            m_axi_araddr  <= cdc_req_addr;
                            m_axi_arvalid <= 1'b1;
                            m_axi_rready  <= 1'b1;
                            axi_state     <= AXI_READ_ACK;
                        end
                    end
                end

                AXI_WRITE_ACK: begin
                    if (m_axi_awvalid && m_axi_awready) begin
                        m_axi_awvalid <= 1'b0;
                    end
                    if (m_axi_wvalid && m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                    end
                    if (m_axi_bvalid && m_axi_bready) begin
                        m_axi_bready        <= 1'b0;
                        cdc_resp_status_sys <= m_axi_bresp;
                        ack_gray_sys        <= req_gray_s_sync;
                        axi_state           <= AXI_IDLE;
                    end
                end

                AXI_READ_ACK: begin
                    if (m_axi_arvalid && m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                    end
                    if (m_axi_rvalid && m_axi_rready) begin
                        m_axi_rready        <= 1'b0;
                        cdc_resp_rdata_sys  <= m_axi_rdata;
                        cdc_resp_status_sys <= m_axi_rresp;
                        ack_gray_sys        <= req_gray_s_sync;
                        axi_state           <= AXI_IDLE;
                    end
                end

                default: axi_state <= AXI_IDLE;
            endcase
        end
    end

endmodule : sc_pcie_axi_bridge
