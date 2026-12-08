// Xilinx Artix-7 Physical Top-Level SoC Wrapper (Trenz TE0712-02-72I33-A / XC7A100T-2FGG484I)
// Carrier Board: Boggs Systems SC200-PCB-MEZZ-REV2
// Connects MGT PCIe Gen2 x4 (pcie_7x_0), LVDS_25 100 MHz System Oscillator & XY2-100 Galvo PHY,
// and LVCMOS33 Zone-A Safety Interlocks + Multi-Modal Actuator Pins.

module sc_artix7_pcie_top
    import sc_pkg::*;
(
    // 100 MHz Differential System Clock (Bank 15 LVDS_25 MRCC)
    input  logic       sys_clk_100m_p,
    input  logic       sys_clk_100m_n,

    // PCIe Gen2 x4 MGT Reference Clock (100 MHz, GTP Quad 216) & PERST#
    input  logic       pcie_refclk_100m_p,
    input  logic       pcie_refclk_100m_n,
    input  logic       pcie_perst_n,
    input  logic [3:0] pcie_rx_p,
    input  logic [3:0] pcie_rx_n,
    output logic [3:0] pcie_tx_p,
    output logic [3:0] pcie_tx_n,

    // Physical Zone-A Safety Interlock Loop Inputs (Bank 34 LVCMOS33)
    input  logic       estop_closed_ok_i,
    input  logic       brake_locked_ok_i,
    input  logic       fiber_ok_i,
    input  logic       foot_pedal_i,
    input  logic       shutter_closed_sensor_i,
    input  logic       ecg_rwave_ok_i,

    // PHY 0: Differential LVDS_25 XY2-100 Galvo Bus (Bank 15 LVDS_25)
    output logic       xy2_sendclk_p,
    output logic       xy2_sendclk_n,
    output logic       xy2_sync_p,
    output logic       xy2_sync_n,
    output logic       xy2_chx_p,
    output logic       xy2_chx_n,
    output logic       xy2_chy_p,
    output logic       xy2_chy_n,
    input  logic       xy2_status_rx_p,
    input  logic       xy2_status_rx_n,

    // PHY 0 / SAF-01: 1030 nm AOM RF Gate, 635 nm Aiming Reticle & 24V Shutter Coil (Bank 34 LVCMOS33)
    output logic       laser_gate_o,
    output logic       shutter_24v_en_o,
    output logic       aiming_beam_en_o,

    // PHY 1: Phased-Array HIFU SPI + RF Gate + Active-Low Crowbar (Bank 34 LVCMOS33)
    output logic       hifu_spi_cs_n_o,
    output logic       hifu_spi_sclk_o,
    output logic       hifu_spi_mosi_o,
    output logic       hifu_rf_gate_o,
    output logic       hifu_crowbar_n_o,

    // PHY 2: ISO 11898-1 CAN-FD Transceiver + 24V Fail-Safe Brake Release (Bank 34 LVCMOS33)
    output logic       canfd_tx_o,
    output logic       robot_brake_release_24v_o,

    // PHY 3: 3-Axis Piezo Micro-Stage 24-bit SPI DAC + Enable Gate (Bank 14 LVCMOS33)
    output logic       piezo_gate_o,
    output logic       piezo_dac_sclk_o,
    output logic       piezo_dac_sync_n_o,
    output logic       piezo_dac_sdin_o,

    // PHY 4: Cardiac ECG-Gated IRE High-Voltage Trigger + Electrode Select Summary (Bank 14 LVCMOS33)
    output logic       ire_hv_pulse_o,
    output logic [3:0] ire_electrode_bank_o,

    // PHY 5: Fluidics Irrigation/Suction/Purge 16-bit Hardware PWM Pins (Bank 14 LVCMOS33)
    output logic       fluidics_gate_o,
    output logic       fluidics_pwm_pin_a_o,
    output logic       fluidics_pwm_pin_b_o,
    output logic       fluidics_pwm_pin_c_o,

    // Carrier Status LEDs (SC200-PCB-MEZZ-REV2)
    output logic       led_pcie_link_up_o,
    output logic       led_saf01_fault_o
);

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

    // XY2-100 Differential LVDS_25 Buffers
    logic xy2_sendclk, xy2_sync, xy2_chx, xy2_chy, xy2_status_rx;
    OBUFDS u_obufds_xy2_clk  (.I(xy2_sendclk), .O(xy2_sendclk_p), .OB(xy2_sendclk_n));
    OBUFDS u_obufds_xy2_sync (.I(xy2_sync),    .O(xy2_sync_p),    .OB(xy2_sync_n));
    OBUFDS u_obufds_xy2_chx  (.I(xy2_chx),     .O(xy2_chx_p),     .OB(xy2_chx_n));
    OBUFDS u_obufds_xy2_chy  (.I(xy2_chy),     .O(xy2_chy_p),     .OB(xy2_chy_n));
    IBUFDS u_ibufds_xy2_stat (.I(xy2_status_rx_p), .IB(xy2_status_rx_n), .O(xy2_status_rx));

    // Synchronize active-low PCIe reset into 100 MHz sys_clk domain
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

    // pcie_7x_0 <-> sc_pcie_axi_bridge signals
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

    // Xilinx 7-Series Integrated Block for PCI Express (Gen2 x4, 64-bit AXI-Stream @ 125 MHz)
    pcie_7x_0 u_pcie_ep (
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
    );

    // 100 MHz AXI4-Lite BAR0 Bus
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

    logic [15:0] unused_laser_dac, unused_ire_mask, unused_ire_dac;
    logic [15:0] unused_piezo_a, unused_piezo_b, unused_piezo_c;
    logic [15:0] unused_pwm_a, unused_pwm_b, unused_pwm_c;
    logic [47:0] unused_servo_vel;

    sc_fpga_top u_sc_fpga_top (
        .clk                       (sys_clk_100m),
        .rst_n                     (sys_rst_n),
        .s_axi_awaddr              (axi_awaddr),
        .s_axi_awvalid             (axi_awvalid),
        .s_axi_awready             (axi_awready),
        .s_axi_wdata               (axi_wdata),
        .s_axi_wstrb               (axi_wstrb),
        .s_axi_wvalid              (axi_wvalid),
        .s_axi_wready              (axi_wready),
        .s_axi_bresp               (axi_bresp),
        .s_axi_bvalid              (axi_bvalid),
        .s_axi_bready              (axi_bready),
        .s_axi_araddr              (axi_araddr),
        .s_axi_arvalid             (axi_arvalid),
        .s_axi_arready             (axi_arready),
        .s_axi_rdata               (axi_rdata),
        .s_axi_rresp               (axi_rresp),
        .s_axi_rvalid              (axi_rvalid),
        .s_axi_rready              (axi_rready),
        .estop_closed_ok_i         (estop_closed_ok_i),
        .brake_locked_ok_i         (brake_locked_ok_i),
        .fiber_ok_i                (fiber_ok_i),
        .foot_pedal_i              (foot_pedal_i),
        .shutter_closed_sensor_i   (shutter_closed_sensor_i),
        .xy2_sendclk_o             (xy2_sendclk),
        .xy2_sync_o                (xy2_sync),
        .xy2_chx_o                 (xy2_chx),
        .xy2_chy_o                 (xy2_chy),
        .xy2_status_rx_i           (xy2_status_rx),
        .laser_gate_o              (laser_gate_o),
        .laser_power_dac_o         (unused_laser_dac),
        .shutter_24v_en_o          (shutter_24v_en_o),
        .aiming_beam_en_o          (aiming_beam_en_o),
        .ecg_rwave_ok_i            (ecg_rwave_ok_i),
        .hifu_spi_cs_n_o           (hifu_spi_cs_n_o),
        .hifu_spi_sclk_o           (hifu_spi_sclk_o),
        .hifu_spi_mosi_o           (hifu_spi_mosi_o),
        .hifu_rf_gate_o            (hifu_rf_gate_o),
        .hifu_crowbar_n_o          (hifu_crowbar_n_o),
        .canfd_tx_o                (canfd_tx_o),
        .robot_brake_release_24v_o (robot_brake_release_24v_o),
        .servo_velocity_cmd_o      (unused_servo_vel),
        .piezo_gate_o              (piezo_gate_o),
        .piezo_dac_a_o             (unused_piezo_a),
        .piezo_dac_b_o             (unused_piezo_b),
        .piezo_dac_c_o             (unused_piezo_c),
        .piezo_dac_sclk_o          (piezo_dac_sclk_o),
        .piezo_dac_sync_n_o        (piezo_dac_sync_n_o),
        .piezo_dac_sdin_o          (piezo_dac_sdin_o),
        .ire_hv_pulse_o            (ire_hv_pulse_o),
        .ire_electrode_mask_o      (unused_ire_mask),
        .ire_hv_dac_o              (unused_ire_dac),
        .fluidics_gate_o           (fluidics_gate_o),
        .fluidics_pwm_a_o          (unused_pwm_a),
        .fluidics_pwm_b_o          (unused_pwm_b),
        .fluidics_pwm_c_o          (unused_pwm_c),
        .fluidics_pwm_pin_a_o      (fluidics_pwm_pin_a_o),
        .fluidics_pwm_pin_b_o      (fluidics_pwm_pin_b_o),
        .fluidics_pwm_pin_c_o      (fluidics_pwm_pin_c_o),
        .saf01_fault_latched_o     (saf01_fault_latched)
    );

    assign ire_electrode_bank_o = unused_ire_mask[3:0];
    assign led_pcie_link_up_o   = pcie_user_lnk_up;
    assign led_saf01_fault_o    = saf01_fault_latched;

endmodule : sc_artix7_pcie_top
