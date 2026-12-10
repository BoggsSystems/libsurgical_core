// Stage-8A Factory Acceptance Test (FAT) Artix-7 PCIe Top-Level Wrapper (IB-001)
// Target:  Trenz TE0712-02-72I33-A (Xilinx Artix-7 XC7A100T-2FGG484I)
// Carrier: Boggs Systems SC200-PCB-MEZZ-REV2
// SC-200 REV 2.2 PCIe contract: Gen2 ONLY (5.0 GT/s per lane, 8b/10b), x1/x2/x4 selectable via
// PCIE_LINK_WIDTH (default x4), 100 MHz HCSL REFCLK on GTP Quad 216 (MGTREFCLK0). Never Gen3 8.0 GT/s.
//
// Cleanroom IP Guarantee: ZERO clinical DSP, galvo trajectory demux, or SDF ablation RTL.
// Instantiates pcie_7x_0 (shared_logic_in_core=true) -> sc_pcie_axi_bridge -> sc_fpga_diag_fat.

module sc_artix7_diag_pcie_top
    import sc_pkg::*;
#(
    parameter int unsigned PCIE_LINK_WIDTH = 4   // 1, 2 or 4 lanes (Gen2 5.0 GT/s each)
) (
    // 100 MHz Differential System Clock (Bank 15 LVDS_25 MRCC)
    input  logic       sys_clk_100m_p,
    input  logic       sys_clk_100m_n,

    // PCIe Gen2 MGT Reference Clock (100 MHz HCSL, GTP Quad 216) & PERST#
    input  logic       pcie_refclk_100m_p,
    input  logic       pcie_refclk_100m_n,
    input  logic       pcie_perst_n,
    input  logic [PCIE_LINK_WIDTH-1:0] pcie_rx_p,
    input  logic [PCIE_LINK_WIDTH-1:0] pcie_rx_n,
    output logic [PCIE_LINK_WIDTH-1:0] pcie_tx_p,
    output logic [PCIE_LINK_WIDTH-1:0] pcie_tx_n,

    // Stage-8A Hardware Safety Fault & Interlock Pins (Bank 34 LVCMOS33)
    input  logic       estop_closed_ok_i,
    input  logic       shutter_closed_sensor_i,
    input  logic       fault_inject_i,

    // 6-PHY Electrical Loopback Harness (Bank 34 / Bank 14 LVCMOS33)
    output logic [5:0] phy_lb_tx_o,
    input  logic [5:0] phy_lb_rx_i,

    // Actuation Enable Gates & 24V Shutter Coil (BNC1 <2.0 us scope target)
    output logic [5:0] actuation_en_o,
    output logic       shutter_24v_en_o,
    output logic       pacer_tick_o,

`ifdef SC200_PCIE_SIM
    // ---- Simulation-only ports (pcie_7x_0_sim_stub.sv Root-Complex model) ----
    input  logic        sim_pcie_user_clk_i,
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
    output logic        sim_ep_idle_o,
    output logic [3:0]  sim_lnksta_cls_o,
    output logic [5:0]  sim_lnksta_nlw_o,
    output logic [31:0] sim_msi_count_o,
    output logic [31:0] sim_ur_count_o,
`endif

    // Carrier Status LEDs (Bank 14 LVCMOS33)
    output logic       led_pcie_link_up_o,
    output logic       led_saf01_fault_o
);

    initial begin
        if (!((PCIE_LINK_WIDTH == 1) || (PCIE_LINK_WIDTH == 2) || (PCIE_LINK_WIDTH == 4))) begin
            $error("sc_artix7_diag_pcie_top: PCIE_LINK_WIDTH must be 1, 2 or 4 (Gen2 x1/x2/x4)");
        end
    end

    logic sys_clk_100m_ibuf;
    logic sys_clk_100m;
    logic pcie_refclk_100m;
    logic pcie_perst_n_ibuf;

    IBUFDS u_ibufds_sysclk (
        .I  (sys_clk_100m_p),
        .IB (sys_clk_100m_n),
        .O  (sys_clk_100m_ibuf)
    );
    BUFG u_bufg_sysclk (
        .I (sys_clk_100m_ibuf),
        .O (sys_clk_100m)
    );

    IBUFDS_GTE2 u_ibufds_pcie_refclk (
        .O     (pcie_refclk_100m),
        .ODIV2 (),
        .CEB   (1'b0),
        .I     (pcie_refclk_100m_p),
        .IB    (pcie_refclk_100m_n)
    );

    IBUF u_ibuf_perst (
        .I (pcie_perst_n),
        .O (pcie_perst_n_ibuf)
    );

    logic pcie_user_clk;
    logic pcie_user_reset;
    logic pcie_user_lnk_up;
    logic pcie_rst_n;
    assign pcie_rst_n = !pcie_user_reset;

    (* ASYNC_REG = "TRUE" *) logic [1:0] sys_rst_sync;
    always_ff @(posedge sys_clk_100m or negedge pcie_perst_n_ibuf) begin
        if (!pcie_perst_n_ibuf) begin
            sys_rst_sync <= 2'b00;
        end else begin
            sys_rst_sync <= {sys_rst_sync[0], pcie_rst_n};
        end
    end
    logic sys_rst_n;
    assign sys_rst_n = sys_rst_sync[1];

    logic [63:0] s_axis_tx_tdata;
    logic [7:0]  s_axis_tx_tkeep;
    logic        s_axis_tx_tlast;
    logic        s_axis_tx_tvalid;
    logic        s_axis_tx_tready;
    logic [3:0]  s_axis_tx_tuser;

    logic [63:0] m_axis_rx_tdata;
    logic [7:0]  m_axis_rx_tkeep;
    logic        m_axis_rx_tlast;
    logic        m_axis_rx_tvalid;
    logic        m_axis_rx_tready;
    logic [21:0] m_axis_rx_tuser;

    logic        cfg_interrupt;
    logic        cfg_interrupt_rdy;
    logic [7:0]  cfg_interrupt_di;
    logic [7:0]  cfg_bus_number;
    logic [4:0]  cfg_device_number;
    logic [2:0]  cfg_function_number;

    pcie_7x_0
`ifdef SC200_PCIE_SIM
    #(
        .LINK_WIDTH      (PCIE_LINK_WIDTH),
        .LINK_SPEED_CODE (2)
    )
`endif
    u_pcie_ep (
        .pci_exp_txp               (pcie_tx_p),
        .pci_exp_txn               (pcie_tx_n),
        .pci_exp_rxp               (pcie_rx_p),
        .pci_exp_rxn               (pcie_rx_n),
        .sys_clk                   (pcie_refclk_100m),
        .sys_rst_n                 (pcie_perst_n_ibuf),
        .user_clk_out              (pcie_user_clk),
        .user_reset_out            (pcie_user_reset),
        .user_lnk_up               (pcie_user_lnk_up),
        .s_axis_tx_tready          (s_axis_tx_tready),
        .s_axis_tx_tdata           (s_axis_tx_tdata),
        .s_axis_tx_tkeep           (s_axis_tx_tkeep),
        .s_axis_tx_tuser           (s_axis_tx_tuser),
        .s_axis_tx_tlast           (s_axis_tx_tlast),
        .s_axis_tx_tvalid          (s_axis_tx_tvalid),
        .m_axis_rx_tdata           (m_axis_rx_tdata),
        .m_axis_rx_tkeep           (m_axis_rx_tkeep),
        .m_axis_rx_tlast           (m_axis_rx_tlast),
        .m_axis_rx_tvalid          (m_axis_rx_tvalid),
        .m_axis_rx_tready          (m_axis_rx_tready),
        .m_axis_rx_tuser           (m_axis_rx_tuser),
        .cfg_interrupt             (cfg_interrupt),
        .cfg_interrupt_rdy         (cfg_interrupt_rdy),
        .cfg_interrupt_assert      (1'b0),
        .cfg_interrupt_di          (cfg_interrupt_di),
        .cfg_interrupt_do          (),
        .cfg_interrupt_mmenable    (),
        .cfg_interrupt_msienable   (),
        .cfg_interrupt_msixenable  (),
        .cfg_interrupt_msixfm      (),
        .cfg_interrupt_stat        (1'b0),
        .cfg_pciecap_interrupt_msgnum (5'd0),
        .cfg_bus_number            (cfg_bus_number),
        .cfg_device_number         (cfg_device_number),
        .cfg_function_number       (cfg_function_number)
`ifdef SC200_PCIE_SIM
        ,
        .sim_user_clk_i            (sim_pcie_user_clk_i),
        .sim_rc_req_tdata          (sim_rc_req_tdata),
        .sim_rc_req_tkeep          (sim_rc_req_tkeep),
        .sim_rc_req_tlast          (sim_rc_req_tlast),
        .sim_rc_req_tvalid         (sim_rc_req_tvalid),
        .sim_rc_req_tready         (sim_rc_req_tready),
        .sim_rc_cpl_tdata          (sim_rc_cpl_tdata),
        .sim_rc_cpl_tkeep          (sim_rc_cpl_tkeep),
        .sim_rc_cpl_tlast          (sim_rc_cpl_tlast),
        .sim_rc_cpl_tvalid         (sim_rc_cpl_tvalid),
        .sim_rc_cpl_tready         (sim_rc_cpl_tready),
        .sim_ep_idle_o             (sim_ep_idle_o),
        .sim_lnksta_cls_o          (sim_lnksta_cls_o),
        .sim_lnksta_nlw_o          (sim_lnksta_nlw_o),
        .sim_msi_count_o           (sim_msi_count_o),
        .sim_ur_count_o            (sim_ur_count_o)
`else
        ,
        .tx_cfg_gnt                (1'b1),
        .rx_np_ok                  (1'b1),
        .rx_np_req                 (1'b1),
        .fc_sel                    (3'b000),
        .cfg_mgmt_di               (32'h0),
        .cfg_mgmt_byte_en          (4'h0),
        .cfg_mgmt_dwaddr           (10'h0),
        .cfg_mgmt_wr_en            (1'b0),
        .cfg_mgmt_rd_en            (1'b0),
        .cfg_mgmt_wr_readonly      (1'b0),
        .cfg_mgmt_wr_rw1c_as_rw    (1'b0),
        .cfg_err_ecrc              (1'b0),
        .cfg_err_ur                (1'b0),
        .cfg_err_cpl_timeout       (1'b0),
        .cfg_err_cpl_unexpect      (1'b0),
        .cfg_err_cpl_abort         (1'b0),
        .cfg_err_posted            (1'b0),
        .cfg_err_cor               (1'b0),
        .cfg_err_atomic_egress_blocked (1'b0),
        .cfg_err_internal_cor      (1'b0),
        .cfg_err_malformed         (1'b0),
        .cfg_err_mc_blocked        (1'b0),
        .cfg_err_poisoned          (1'b0),
        .cfg_err_norecovery        (1'b0),
        .cfg_err_tlp_cpl_header    (48'h0),
        .cfg_err_locked            (1'b0),
        .cfg_err_acs               (1'b0),
        .cfg_err_internal_uncor    (1'b0),
        .cfg_err_aer_headerlog     (128'h0),
        .cfg_aer_interrupt_msgnum  (5'h0),
        .cfg_trn_pending           (1'b0),
        .cfg_pm_halt_aspm_l0s      (1'b0),
        .cfg_pm_halt_aspm_l1       (1'b0),
        .cfg_pm_force_state_en     (1'b0),
        .cfg_pm_force_state        (2'b00),
        .cfg_dsn                   (64'h0000_0001_0100_0A35),
        .cfg_turnoff_ok            (1'b0),
        .cfg_pm_wake               (1'b0),
        .cfg_pm_send_pme_to        (1'b0),
        .cfg_ds_bus_number         (8'h00),
        .cfg_ds_device_number      (5'h00),
        .cfg_ds_function_number    (3'h0),
        .pl_directed_link_change   (2'b00),
        .pl_directed_link_width    (2'b00),
        .pl_directed_link_speed    (1'b0),
        .pl_directed_link_auton    (1'b0),
        .pl_upstream_prefer_deemph (1'b1),
        .pl_transmit_hot_rst       (1'b0),
        .pl_downstream_deemph_source (1'b0),
        .pipe_mmcm_rst_n           (1'b1),
        .pcie_drp_clk              (1'b0),
        .pcie_drp_en               (1'b0),
        .pcie_drp_we               (1'b0),
        .pcie_drp_addr             (9'h0),
        .pcie_drp_di               (16'h0)
`endif
    );

    logic [11:0] axi_awaddr, axi_araddr;
    logic        axi_awvalid, axi_awready, axi_wvalid, axi_wready, axi_bvalid, axi_bready;
    logic        axi_arvalid, axi_arready, axi_rvalid, axi_rready;
    logic [31:0] axi_wdata, axi_rdata;
    logic [3:0]  axi_wstrb;
    logic [1:0]  axi_bresp, axi_rresp;
    logic        saf01_fault_latched;

    sc_pcie_axi_bridge u_pcie_bridge (
        .pcie_clk              (pcie_user_clk),
        .pcie_rst_n            (pcie_rst_n),
        .cfg_completer_id_i    ({cfg_bus_number, cfg_device_number, cfg_function_number}),
        .m_axis_rx_tdata       (m_axis_rx_tdata),
        .m_axis_rx_tkeep       (m_axis_rx_tkeep),
        .m_axis_rx_tlast       (m_axis_rx_tlast),
        .m_axis_rx_tvalid      (m_axis_rx_tvalid),
        .m_axis_rx_tready      (m_axis_rx_tready),
        .m_axis_rx_tuser       (m_axis_rx_tuser),
        .s_axis_tx_tdata       (s_axis_tx_tdata),
        .s_axis_tx_tkeep       (s_axis_tx_tkeep),
        .s_axis_tx_tlast       (s_axis_tx_tlast),
        .s_axis_tx_tvalid      (s_axis_tx_tvalid),
        .s_axis_tx_tready      (s_axis_tx_tready),
        .s_axis_tx_tuser       (s_axis_tx_tuser),
        .cfg_interrupt_o       (cfg_interrupt),
        .cfg_interrupt_rdy_i   (cfg_interrupt_rdy),
        .cfg_interrupt_di_o    (cfg_interrupt_di),
        .sys_clk               (sys_clk_100m),
        .sys_rst_n             (sys_rst_n),
        .saf01_fault_latched_i (saf01_fault_latched),
        .m_axi_awaddr          (axi_awaddr),
        .m_axi_awvalid         (axi_awvalid),
        .m_axi_awready         (axi_awready),
        .m_axi_wdata           (axi_wdata),
        .m_axi_wstrb           (axi_wstrb),
        .m_axi_wvalid          (axi_wvalid),
        .m_axi_wready          (axi_wready),
        .m_axi_bresp           (axi_bresp),
        .m_axi_bvalid          (axi_bvalid),
        .m_axi_bready          (axi_bready),
        .m_axi_araddr          (axi_araddr),
        .m_axi_arvalid         (axi_arvalid),
        .m_axi_arready         (axi_arready),
        .m_axi_rdata           (axi_rdata),
        .m_axi_rresp           (axi_rresp),
        .m_axi_rvalid          (axi_rvalid),
        .m_axi_rready          (axi_rready)
    );

    sc_fpga_diag_fat u_sc_fpga_diag_fat (
        .clk                     (sys_clk_100m),
        .rst_n                   (sys_rst_n),
        .s_axi_awaddr            (axi_awaddr),
        .s_axi_awvalid           (axi_awvalid),
        .s_axi_awready           (axi_awready),
        .s_axi_wdata             (axi_wdata),
        .s_axi_wstrb             (axi_wstrb),
        .s_axi_wvalid            (axi_wvalid),
        .s_axi_wready            (axi_wready),
        .s_axi_bresp             (axi_bresp),
        .s_axi_bvalid            (axi_bvalid),
        .s_axi_bready            (axi_bready),
        .s_axi_araddr            (axi_araddr),
        .s_axi_arvalid           (axi_arvalid),
        .s_axi_arready           (axi_arready),
        .s_axi_rdata             (axi_rdata),
        .s_axi_rresp             (axi_rresp),
        .s_axi_rvalid            (axi_rvalid),
        .s_axi_rready            (axi_rready),
        .estop_closed_ok_i       (estop_closed_ok_i),
        .shutter_closed_sensor_i (shutter_closed_sensor_i),
        .fault_inject_i          (fault_inject_i),
        .phy_lb_tx_o             (phy_lb_tx_o),
        .phy_lb_rx_i             (phy_lb_rx_i),
        .actuation_en_o          (actuation_en_o),
        .shutter_24v_en_o        (shutter_24v_en_o),
        .pacer_tick_o            (pacer_tick_o),
        .saf01_fault_latched_o   (saf01_fault_latched)
    );

    assign led_pcie_link_up_o = pcie_user_lnk_up;
    assign led_saf01_fault_o  = saf01_fault_latched;

endmodule
