// Self-Checking SystemVerilog Testbench for Phase 1A:
//   1. Xilinx 7-Series PCIe TLP-to-AXI4-Lite CDC Bridge (125 MHz <-> 100 MHz):
//      64-bit AXI4-Stream MWr / MRd -> CplD across BAR0 0x000-0x088 + <10 ns SAF-01 Fault MSI
//   2. Genuine ISO 11898-1:2015 CAN-FD Frame Receiver & Independent CRC-17 / Dynamic+Fixed Stuffing Verifier
//   3. PHY 3 24-bit 3-Channel SPI DAC Serializer & PHY 5 16-bit Physical PWM Duty Verifier

`timescale 1ns/1ps

module tb_sc_pcie_and_canfd;
    import sc_pkg::*;

    // Asynchronous Dual Clocks: 125 MHz PCIe user_clk (8.0 ns) & 100 MHz sys_clk (10.0 ns)
    logic pcie_clk  = 1'b0;
    logic pcie_rst_n = 1'b0;
    logic sys_clk   = 1'b0;
    logic sys_rst_n = 1'b0;

    always #4.0 pcie_clk = ~pcie_clk; // 125 MHz
    always #5.0 sys_clk  = ~sys_clk;  // 100 MHz

    localparam logic [15:0] COMPLETER_ID = 16'h0100;
    localparam logic [15:0] REQUESTER_ID = 16'h0050;
    localparam int unsigned SIM_CANFD_BIT_CYCLES = 4;

    // PCIe 64-bit AXI4-Stream TLP Channels
    logic [63:0] m_axis_rx_tdata  = 64'd0;
    logic [7:0]  m_axis_rx_tkeep  = 8'h00;
    logic        m_axis_rx_tlast  = 1'b0;
    logic        m_axis_rx_tvalid = 1'b0;
    logic        m_axis_rx_tready;
    logic [21:0] m_axis_rx_tuser  = 22'h00_0004; // Bit [2] = BAR0 hit

    logic [63:0] s_axis_tx_tdata;
    logic [7:0]  s_axis_tx_tkeep;
    logic        s_axis_tx_tlast;
    logic        s_axis_tx_tvalid;
    logic        s_axis_tx_tready = 1'b1;
    logic [3:0]  s_axis_tx_tuser;

    logic        cfg_interrupt;
    logic        cfg_interrupt_rdy = 1'b0;
    logic [7:0]  cfg_interrupt_di;

    // 100 MHz AXI4-Lite Interconnect (Bridge -> sc_fpga_top)
    logic [11:0] axi_awaddr;
    logic        axi_awvalid;
    logic        axi_awready;
    logic [31:0] axi_wdata;
    logic [3:0]  axi_wstrb;
    logic        axi_wvalid;
    logic        axi_wready;
    logic [1:0]  axi_bresp;
    logic        axi_bvalid;
    logic        axi_bready;
    logic [11:0] axi_araddr;
    logic        axi_arvalid;
    logic        axi_arready;
    logic [31:0] axi_rdata;
    logic [1:0]  axi_rresp;
    logic        axi_rvalid;
    logic        axi_rready;

    // Physical Zone-A Pins
    logic        estop_closed_ok = 1'b1;
    logic        brake_locked_ok = 1'b1;
    logic        fiber_ok        = 1'b1;
    logic        foot_pedal      = 1'b1;
    logic        ecg_rwave_ok    = 1'b1;
    logic        shutter_24v_en;
    logic        shutter_closed_sensor;
    assign shutter_closed_sensor = !shutter_24v_en;

    logic        xy2_sendclk, xy2_sync, xy2_chx, xy2_chy;
    logic        laser_gate, aiming_beam_en;
    logic [15:0] laser_power_dac;
    logic        hifu_spi_cs_n, hifu_spi_sclk, hifu_spi_mosi, hifu_rf_gate, hifu_crowbar_n;
    logic        canfd_tx, robot_brake_release_24v;
    logic [47:0] servo_velocity_cmd;
    logic        piezo_gate, piezo_dac_sclk, piezo_dac_sync_n, piezo_dac_sdin;
    logic [15:0] piezo_dac_a, piezo_dac_b, piezo_dac_c;
    logic        ire_hv_pulse;
    logic [15:0] ire_electrode_mask, ire_hv_dac;
    logic        fluidics_gate, fluidics_pwm_pin_a, fluidics_pwm_pin_b, fluidics_pwm_pin_c;
    logic [15:0] fluidics_pwm_a, fluidics_pwm_b, fluidics_pwm_c;
    logic        saf01_fault_latched;

    sc_pcie_axi_bridge u_pcie_bridge (
        .pcie_clk              (pcie_clk),
        .pcie_rst_n            (pcie_rst_n),
        .cfg_completer_id_i    (COMPLETER_ID),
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
        .sys_clk               (sys_clk),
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

    sc_fpga_top #(
        .PACER_CYCLES_P       (180),
        .XY2_HALF_BIT_P       (2),
        .WATCHDOG_CYCLES_P    (50000),
        .SHUTTER_MAX_CYCLES_P (200),
        .HIFU_HALF_BIT_P      (2),
        .CANFD_BIT_CYCLES_P   (SIM_CANFD_BIT_CYCLES),
        .PIEZO_SPI_HALF_BIT_P (1),
        .FLUIDICS_PWM_MAX_P   (16'd64)
    ) u_fpga_top (
        .clk                       (sys_clk),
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
        .estop_closed_ok_i         (estop_closed_ok),
        .brake_locked_ok_i         (brake_locked_ok),
        .fiber_ok_i                (fiber_ok),
        .foot_pedal_i              (foot_pedal),
        .shutter_closed_sensor_i   (shutter_closed_sensor),
        .xy2_sendclk_o             (xy2_sendclk),
        .xy2_sync_o                (xy2_sync),
        .xy2_chx_o                 (xy2_chx),
        .xy2_chy_o                 (xy2_chy),
        .xy2_status_rx_i           (1'b0),
        .laser_gate_o              (laser_gate),
        .laser_power_dac_o         (laser_power_dac),
        .shutter_24v_en_o          (shutter_24v_en),
        .aiming_beam_en_o          (aiming_beam_en),
        .ecg_rwave_ok_i            (ecg_rwave_ok),
        .hifu_spi_cs_n_o           (hifu_spi_cs_n),
        .hifu_spi_sclk_o           (hifu_spi_sclk),
        .hifu_spi_mosi_o           (hifu_spi_mosi),
        .hifu_rf_gate_o            (hifu_rf_gate),
        .hifu_crowbar_n_o          (hifu_crowbar_n),
        .canfd_tx_o                (canfd_tx),
        .robot_brake_release_24v_o (robot_brake_release_24v),
        .servo_velocity_cmd_o      (servo_velocity_cmd),
        .piezo_gate_o              (piezo_gate),
        .piezo_dac_a_o             (piezo_dac_a),
        .piezo_dac_b_o             (piezo_dac_b),
        .piezo_dac_c_o             (piezo_dac_c),
        .piezo_dac_sclk_o          (piezo_dac_sclk),
        .piezo_dac_sync_n_o        (piezo_dac_sync_n),
        .piezo_dac_sdin_o          (piezo_dac_sdin),
        .ire_hv_pulse_o            (ire_hv_pulse),
        .ire_electrode_mask_o      (ire_electrode_mask),
        .ire_hv_dac_o              (ire_hv_dac),
        .fluidics_gate_o           (fluidics_gate),
        .fluidics_pwm_a_o          (fluidics_pwm_a),
        .fluidics_pwm_b_o          (fluidics_pwm_b),
        .fluidics_pwm_c_o          (fluidics_pwm_c),
        .fluidics_pwm_pin_a_o      (fluidics_pwm_pin_a),
        .fluidics_pwm_pin_b_o      (fluidics_pwm_pin_b),
        .fluidics_pwm_pin_c_o      (fluidics_pwm_pin_c),
        .saf01_fault_latched_o     (saf01_fault_latched)
    );

    // =========================================================================
    // PCIe 32-bit MWr & MRd -> CplD TLP Tasks (125 MHz AXI4-Stream)
    // =========================================================================
    logic [7:0] next_tlp_tag = 8'h10;

    task automatic pcie_bar0_mwr32(input logic [11:0] bar0_offset, input logic [31:0] wdata);
        logic [31:0] dw0, dw1, dw2;
        begin
            next_tlp_tag = next_tlp_tag + 8'd1;
            dw0 = {1'b0, 2'b10 /* 3DW+Data */, 5'b00000 /* MWr */, 1'b0, 3'b000, 4'b0000, 1'b0, 1'b0, 2'b00, 2'b00, 10'd1};
            dw1 = {REQUESTER_ID, next_tlp_tag, 4'h0, 4'hF};
            dw2 = {20'hFE00_0, bar0_offset[11:2], 2'b00};

            @(posedge pcie_clk);
            while (!m_axis_rx_tready) @(posedge pcie_clk);
            m_axis_rx_tdata  <= {dw1, dw0};
            m_axis_rx_tkeep  <= 8'hFF;
            m_axis_rx_tlast  <= 1'b0;
            m_axis_rx_tvalid <= 1'b1;

            @(posedge pcie_clk);
            while (!m_axis_rx_tready) @(posedge pcie_clk);
            m_axis_rx_tdata  <= {wdata, dw2};
            m_axis_rx_tkeep  <= 8'hFF;
            m_axis_rx_tlast  <= 1'b1;
            m_axis_rx_tvalid <= 1'b1;

            @(posedge pcie_clk);
            while (!m_axis_rx_tready) @(posedge pcie_clk);
            m_axis_rx_tvalid <= 1'b0;
            m_axis_rx_tlast  <= 1'b0;
            m_axis_rx_tkeep  <= 8'h00;

            // Wait for posted write CDC commit before next TLP
            repeat (12) @(posedge pcie_clk);
        end
    endtask

    task automatic pcie_bar0_mrd32(input logic [11:0] bar0_offset, output logic [31:0] rdata);
        logic [31:0] dw0, dw1, dw2;
        logic [63:0] cpl_b0, cpl_b1;
        logic [7:0]  exp_tag;
        begin
            next_tlp_tag = next_tlp_tag + 8'd1;
            exp_tag      = next_tlp_tag;
            dw0 = {1'b0, 2'b00 /* 3DW NoData */, 5'b00000 /* MRd */, 1'b0, 3'b000, 4'b0000, 1'b0, 1'b0, 2'b00, 2'b00, 10'd1};
            dw1 = {REQUESTER_ID, exp_tag, 4'h0, 4'hF};
            dw2 = {20'hFE00_0, bar0_offset[11:2], 2'b00};

            @(posedge pcie_clk);
            while (!m_axis_rx_tready) @(posedge pcie_clk);
            m_axis_rx_tdata  <= {dw1, dw0};
            m_axis_rx_tkeep  <= 8'hFF;
            m_axis_rx_tlast  <= 1'b0;
            m_axis_rx_tvalid <= 1'b1;

            @(posedge pcie_clk);
            while (!m_axis_rx_tready) @(posedge pcie_clk);
            m_axis_rx_tdata  <= {32'd0, dw2};
            m_axis_rx_tkeep  <= 8'h0F;
            m_axis_rx_tlast  <= 1'b1;
            m_axis_rx_tvalid <= 1'b1;

            @(posedge pcie_clk);
            while (!m_axis_rx_tready) @(posedge pcie_clk);
            m_axis_rx_tvalid <= 1'b0;
            m_axis_rx_tlast  <= 1'b0;
            m_axis_rx_tkeep  <= 8'h00;

            // Capture 2-beat CplD TLP on s_axis_tx
            while (!(s_axis_tx_tvalid && s_axis_tx_tready)) @(posedge pcie_clk);
            cpl_b0 = s_axis_tx_tdata;
            if (s_axis_tx_tlast !== 1'b0 || cpl_b0[30:24] !== 7'b10_01010 ||
                cpl_b0[63:48] !== COMPLETER_ID || cpl_b0[47:45] !== 3'b000 || cpl_b0[43:32] !== 12'd4) begin
                $fatal(1, "FAIL: Malformed CplD Beat 0 = 0x%016x", cpl_b0);
            end

            @(posedge pcie_clk);
            while (!(s_axis_tx_tvalid && s_axis_tx_tready)) @(posedge pcie_clk);
            cpl_b1 = s_axis_tx_tdata;
            if (s_axis_tx_tlast !== 1'b1 || cpl_b1[31:16] !== REQUESTER_ID ||
                cpl_b1[15:8] !== exp_tag || cpl_b1[6:0] !== bar0_offset[6:0]) begin
                $fatal(1, "FAIL: Malformed CplD Beat 1 = 0x%016x (tag exp 0x%02x)", cpl_b1, exp_tag);
            end
            rdata = cpl_b1[63:32];
            @(posedge pcie_clk);
        end
    endtask

    function automatic logic [63:0] pack_actuator_word(
        input logic [5:0]  seq_id,
        input logic [3:0]  phy_id,
        input logic [2:0]  submode,
        input logic        margin,
        input logic        gate,
        input logic [15:0] ch_c,
        input logic [15:0] ch_b,
        input logic [15:0] ch_a
    );
        logic [62:0] body;
        begin
            body               = {seq_id, phy_id, submode, margin, gate, ch_c, ch_b, ch_a};
            pack_actuator_word = {^body, body};
        end
    endfunction

    task automatic pcie_push_frame64(input logic [63:0] word);
        begin
            pcie_bar0_mwr32(REG_FIFO_PUSH_LO, word[31:0]);
            pcie_bar0_mwr32(REG_FIFO_PUSH_HI, word[63:32]);
        end
    endtask

    // =========================================================================
    // Independent ISO 11898-1:2015 CAN-FD CRC-17 & Unstuffing Verifier
    // =========================================================================
    function automatic logic [16:0] ref_crc17_step(input logic [16:0] c, input logic b);
        logic fb;
        begin
            fb             = b ^ c[16];
            ref_crc17_step = {c[15:0], 1'b0} ^ (fb ? 17'h1685B : 17'h00000);
        end
    endfunction

    function automatic logic [2:0] gray3_to_bin(input logic [2:0] g);
        begin
            gray3_to_bin[2] = g[2];
            gray3_to_bin[1] = g[2] ^ g[1];
            gray3_to_bin[0] = g[2] ^ g[1] ^ g[0];
        end
    endfunction

    task automatic capture_and_verify_canfd_frame(
        input logic [10:0] exp_id,
        input logic [63:0] exp_data64
    );
        logic [85:0] unstuffed_bits;
        int          unstuffed_cnt;
        int          stuff_bit_cnt;
        logic        run_v;
        int          run_l;
        logic        sampled_b;
        logic [16:0] calc_crc17;
        logic [3:0]  rx_sc_field;
        logic [16:0] rx_crc17;
        logic        prev_b;
        logic [9:0]  rx_tail;
        int          i;
        begin
            // Wait for SOF falling edge on canfd_tx, then sample at mid-bit (SIM_CANFD_BIT_CYCLES / 2)
            @(negedge canfd_tx);
            repeat (SIM_CANFD_BIT_CYCLES / 2) @(posedge sys_clk);

            if (canfd_tx !== 1'b0) $fatal(1, "FAIL: CAN-FD SOF bit is not dominant 0");
            unstuffed_bits[85] = 1'b0;
            unstuffed_cnt      = 1;
            stuff_bit_cnt      = 0;
            run_v              = 1'b0;
            run_l              = 1;
            calc_crc17         = ref_crc17_step(17'h10000, 1'b0);

            // Capture dynamically-stuffed SOF..Data until all 86 unstuffed bits arrive
            while (unstuffed_cnt < 86) begin
                repeat (SIM_CANFD_BIT_CYCLES) @(posedge sys_clk);
                sampled_b  = canfd_tx;
                calc_crc17 = ref_crc17_step(calc_crc17, sampled_b);

                if (run_l == 5) begin
                    if (sampled_b !== ~run_v) begin
                        $fatal(1, "FAIL: CAN-FD dynamic stuff bit violation after 5 identical '%b' bits", run_v);
                    end
                    stuff_bit_cnt++;
                    run_v = sampled_b;
                    run_l = 1;
                end else begin
                    unstuffed_bits[85 - unstuffed_cnt] = sampled_b;
                    unstuffed_cnt++;
                    if (sampled_b === run_v) begin
                        run_l++;
                    end else begin
                        run_v = sampled_b;
                        run_l = 1;
                    end
                end
            end

            // Verify ISO 11898-1 CAN-FD Header & 64-bit Data Payload
            if (unstuffed_bits[84:74] !== exp_id)
                $fatal(1, "FAIL: CAN-FD ID = 0x%03x, expected 0x%03x", unstuffed_bits[84:74], exp_id);
            if (unstuffed_bits[73] !== 1'b0 || unstuffed_bits[72] !== 1'b0 ||
                unstuffed_bits[71] !== 1'b1 /* FDF */ || unstuffed_bits[70] !== 1'b0 ||
                unstuffed_bits[69] !== 1'b1 /* BRS */ || unstuffed_bits[68] !== 1'b0 /* ESI */)
                $fatal(1, "FAIL: CAN-FD control bits mismatch = %b", unstuffed_bits[73:68]);
            if (unstuffed_bits[67:64] !== 4'h8)
                $fatal(1, "FAIL: CAN-FD DLC = 0x%0x, expected 0x8", unstuffed_bits[67:64]);
            if (unstuffed_bits[63:0] !== exp_data64)
                $fatal(1, "FAIL: CAN-FD Data64 = 0x%016x, expected 0x%016x", unstuffed_bits[63:0], exp_data64);
            if (stuff_bit_cnt < 4)
                $fatal(1, "FAIL: Expected >=4 dynamic stuff bits in stress payload, got %0d", stuff_bit_cnt);

            // Verify FSB0 (inverse of last data bit)
            prev_b = unstuffed_bits[0];
            repeat (SIM_CANFD_BIT_CYCLES) @(posedge sys_clk);
            if (canfd_tx !== ~prev_b) $fatal(1, "FAIL: CAN-FD FSB0 mismatch");

            // Capture 4-bit Gray-coded Stuff Count + Even Parity
            for (i = 3; i >= 0; i--) begin
                repeat (SIM_CANFD_BIT_CYCLES) @(posedge sys_clk);
                rx_sc_field[i] = canfd_tx;
                calc_crc17     = ref_crc17_step(calc_crc17, canfd_tx);
            end
            if ((^rx_sc_field) !== 1'b0)
                $fatal(1, "FAIL: CAN-FD Stuff Count parity error (sc_field=%b)", rx_sc_field);
            if (gray3_to_bin(rx_sc_field[3:1]) !== stuff_bit_cnt[2:0])
                $fatal(1, "FAIL: CAN-FD Stuff Count Gray=%0d, expected %0d", gray3_to_bin(rx_sc_field[3:1]), stuff_bit_cnt[2:0]);

            // Capture FSB1..FSB5 interleaved every 4 CRC bits + CRC[0] + FSB6
            prev_b = rx_sc_field[0];
            for (i = 16; i >= 0; i--) begin
                if ((i == 16) || (i == 12) || (i == 8) || (i == 4) || (i == 0)) begin
                    repeat (SIM_CANFD_BIT_CYCLES) @(posedge sys_clk);
                    if (canfd_tx !== ~prev_b)
                        $fatal(1, "FAIL: CAN-FD fixed stuff bit mismatch before CRC[%0d]", i);
                end
                repeat (SIM_CANFD_BIT_CYCLES) @(posedge sys_clk);
                rx_crc17[i] = canfd_tx;
                prev_b      = canfd_tx;
            end
            // FSB6 immediately after CRC[0]
            repeat (SIM_CANFD_BIT_CYCLES) @(posedge sys_clk);
            if (canfd_tx !== ~rx_crc17[0])
                $fatal(1, "FAIL: CAN-FD FSB6 mismatch after CRC[0]");

            if (rx_crc17 !== calc_crc17)
                $fatal(1, "FAIL: CAN-FD CRC-17 = 0x%05x, expected 0x%05x", rx_crc17, calc_crc17);

            // Capture CRC Delimiter (1), ACK Slot (1), ACK Delimiter (1), and 7-bit EOF (7'b1111111)
            for (i = 9; i >= 0; i--) begin
                repeat (SIM_CANFD_BIT_CYCLES) @(posedge sys_clk);
                rx_tail[i] = canfd_tx;
            end
            if (rx_tail !== 10'b1_1_1_1111111)
                $fatal(1, "FAIL: CAN-FD Delimiter/ACK/EOF tail = %b, expected all recessive 1s", rx_tail);
        end
    endtask

    logic [31:0] rd32;
    logic [23:0] spi_dac_words [0:2];
    int          ch_i, bit_i;
    int          pwm_hi_a, pwm_hi_b, pwm_hi_c;
    realtime     t_fault_ns, t_msi_ns, msi_latency_ns;

    initial begin
        pcie_rst_n = 1'b0;
        sys_rst_n  = 1'b0;
        repeat (12) @(posedge sys_clk);
        pcie_rst_n = 1'b1;
        sys_rst_n  = 1'b1;
        repeat (10) @(posedge pcie_clk);

        // 1. Verify PCIe MRd -> CplD across BAR0 ID & 0x050-0x074 reset defaults
        pcie_bar0_mrd32(REG_FPGA_MAGIC_ID, rd32);
        if (rd32 !== MAGIC_ID_VAL) $fatal(1, "FAIL: PCIe CplD Magic ID = 0x%08x", rd32);
        pcie_bar0_mrd32(REG_FIRMWARE_VERSION, rd32);
        if (rd32 !== FIRMWARE_VER_VAL) $fatal(1, "FAIL: PCIe CplD Firmware Ver = 0x%08x", rd32);
        pcie_bar0_mrd32(REG_PNEUMATIC_CH0_MMHG, rd32);
        if (rd32 !== 32'd260) $fatal(1, "FAIL: PCIe CplD Pneumatic CH0 = %0d", rd32);
        pcie_bar0_mrd32(REG_DRY_PURGE_MLPM, rd32);
        if (rd32 !== 32'd1400) $fatal(1, "FAIL: PCIe CplD Dry Purge = %0d", rd32);

        // Verify PCIe MWr + MRd roundtrip on previously undecoded 0x050-0x074 registers
        pcie_bar0_mwr32(REG_PNEUMATIC_CH2_MMHG, 32'd275);
        pcie_bar0_mwr32(REG_STAGE_TILE_X_UM,    32'hFFFF_FE0C); // -500 um
        pcie_bar0_mwr32(REG_AIMING_BEAM_XY,     32'h00FA_00C8);
        pcie_bar0_mrd32(REG_PNEUMATIC_CH2_MMHG, rd32);
        if (rd32 !== 32'd275) $fatal(1, "FAIL: PCIe BAR0 0x058 R/W mismatch");
        pcie_bar0_mrd32(REG_STAGE_TILE_X_UM, rd32);
        if (rd32 !== 32'hFFFF_FE0C) $fatal(1, "FAIL: PCIe BAR0 0x064 R/W mismatch");
        pcie_bar0_mrd32(REG_AIMING_BEAM_XY, rd32);
        if (rd32 !== 32'h00FA_00C8) $fatal(1, "FAIL: PCIe BAR0 0x074 R/W mismatch");

        // 2. Arm system via PCIe MWr and verify Genuine ISO 11898-1 CAN-FD framing + CRC-17
        pcie_bar0_mwr32(REG_ACTIVE_PHY_MASK, 32'h8000_003F);
        pcie_bar0_mwr32(REG_PACER_CYCLES, 32'd700); // Plenty of cycles for full CAN-FD frame
        pcie_bar0_mwr32(REG_WATCHDOG_HEARTBEAT, 32'd1);
        pcie_bar0_mwr32(REG_SYSTEM_CONTROL, 32'h0000_000B); // Arm + LaserEn + ParityEn

        // Submode 3'b100 -> Arbitration ID 11'h1A4; ch_a=0x0000 (0-run stuffing), ch_b=0xF81F (1-run stuffing), ch_c=0xA55A
        pcie_push_frame64(pack_actuator_word(6'd1, PHY_ROBOT_CANFD, 3'b100, 1'b0, 1'b1, 16'hA55A, 16'hF81F, 16'h0000));
        capture_and_verify_canfd_frame(11'h1A4, {16'h0000, 16'hF81F, 16'hA55A, 8'h00, 4'd0, 1'b1, 3'b100});

        // 3. Verify PHY 3 24-bit 3-Channel SPI DAC Serializer via PCIe MWr
        pcie_bar0_mwr32(REG_PACER_CYCLES, 32'd200);
        pcie_push_frame64(pack_actuator_word(6'd2, PHY_PIEZO_DAC, 3'b000, 1'b0, 1'b1, 16'h5566, 16'h3344, 16'h1122));
        for (ch_i = 0; ch_i < 3; ch_i++) begin
            @(negedge piezo_dac_sync_n);
            for (bit_i = 23; bit_i >= 0; bit_i--) begin
                @(posedge piezo_dac_sclk);
                spi_dac_words[ch_i][bit_i] = piezo_dac_sdin;
            end
            @(posedge piezo_dac_sync_n);
        end
        if (spi_dac_words[0] !== 24'h31_1122 ||
            spi_dac_words[1] !== 24'h32_3344 ||
            spi_dac_words[2] !== 24'h34_5566) begin
            $fatal(1, "FAIL: PHY 3 24-bit SPI DAC words = %06x / %06x / %06x",
                   spi_dac_words[0], spi_dac_words[1], spi_dac_words[2]);
        end

        // 4. Verify PHY 5 16-bit Physical PWM Counter/Comparators via PCIe MWr
        pcie_push_frame64(pack_actuator_word(6'd3, PHY_FLUIDICS_PWM, 3'b000, 1'b0, 1'b1, 16'd32, 16'd16, 16'd48));
        wait (fluidics_gate === 1'b1);
        // Sample across one complete 65-count period (0..64 inclusive since FLUIDICS_PWM_MAX_P=64)
        pwm_hi_a = 0;
        pwm_hi_b = 0;
        pwm_hi_c = 0;
        for (bit_i = 0; bit_i < 65; bit_i++) begin
            @(posedge sys_clk);
            if (fluidics_pwm_pin_a) pwm_hi_a++;
            if (fluidics_pwm_pin_b) pwm_hi_b++;
            if (fluidics_pwm_pin_c) pwm_hi_c++;
        end
        if (pwm_hi_a !== 48 || pwm_hi_b !== 16 || pwm_hi_c !== 32) begin
            $fatal(1, "FAIL: PHY 5 physical PWM high counts = %0d/%0d/%0d, expected 48/16/32",
                   pwm_hi_a, pwm_hi_b, pwm_hi_c);
        end

        // 5. Verify <10 ns SAF-01 Fault MSI Interrupt Assertion & Handshake
        @(negedge sys_clk);
        estop_closed_ok = 1'b0;
        t_fault_ns      = $realtime;
        wait (cfg_interrupt === 1'b1);
        t_msi_ns       = $realtime;
        msi_latency_ns = t_msi_ns - t_fault_ns;
        if (msi_latency_ns >= 10.0) begin
            $fatal(1, "FAIL: SAF-01 Fault MSI latency = %0.3f ns (exceeded 10.0 ns limit!)", msi_latency_ns);
        end
        // Verify all physical PWM/gates immediately dropped
        if (fluidics_pwm_pin_a !== 1'b0 || robot_brake_release_24v !== 1'b0 || shutter_24v_en !== 1'b0) begin
            $fatal(1, "FAIL: Physical actuator pins did not clamp safe on E-Stop!");
        end

        // Complete Xilinx pcie_7x cfg_interrupt_rdy handshake and verify single-shot MSI clear
        @(posedge pcie_clk);
        cfg_interrupt_rdy <= 1'b1;
        @(posedge pcie_clk);
        cfg_interrupt_rdy <= 1'b0;
        #1;
        if (cfg_interrupt !== 1'b0) begin
            $fatal(1, "FAIL: cfg_interrupt did not deassert after cfg_interrupt_rdy handshake!");
        end

        // Verify fault cause readable over PCIe MRd -> CplD
        pcie_bar0_mrd32(REG_INTERLOCK_CAUSE, rd32);
        if (rd32 !== 32'd1) $fatal(1, "FAIL: PCIe CplD REG_INTERLOCK_CAUSE = %0d, expected 1", rd32);

        $display("PASS: PCIe TLP BAR0 CDC Bridge (MWr/MRd/CplD), <10 ns Fault MSI (%0.2f ns), ISO 11898-1 CAN-FD CRC-17, 24-bit SPI DAC & 16-bit PWM verified!",
                 msi_latency_ns);
        $finish;
    end

endmodule : tb_sc_pcie_and_canfd
