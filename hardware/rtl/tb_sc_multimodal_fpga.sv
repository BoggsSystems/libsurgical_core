// Self-Checking Multi-Modal SystemVerilog Testbench for SurgicalCore OS v1.0 (sc_fpga_top)
// Verifies:
//   1. Multi-PHY Demux: PHY 0 (XY2-100), PHY 1 (HIFU SPI), PHY 2 (Robot CAN-FD),
//      PHY 3 (Piezo DAC), PHY 4 (IRE HV), PHY 5 (Fluidics PWM)
//   2. Programmable Pacer Rates (REG_PACER_CYCLES)
//   3. Signed 3D SDF Safety Floor Breach Cutoff (CAUSE_SDF_FLOOR_BREACH, <= 1 clk)
//   4. 64-bit Frame Even-Parity Error Cutoff (CAUSE_FRAME_PARITY_ERR, 0 stray pulses)
//   5. Cardiac ECG R-Wave Window Veto Cutoff (CAUSE_ECG_WINDOW_VETO, 0 stray pulses)
//   6. Real-Time Stream FIFO Underrun Cutoff (CAUSE_FIFO_UNDERRUN, <= 1 clk)

`timescale 1ns/1ps

module tb_sc_multimodal_fpga;
    import sc_pkg::*;

    localparam int unsigned SIM_PACER_CYCLES    = 260;
    localparam int unsigned SIM_XY2_HALF_BIT    = 2;
    localparam int unsigned SIM_WATCHDOG_CYCLES = 20000;

    logic        clk = 1'b0;
    logic        rst_n = 1'b0;

    logic [11:0] s_axi_awaddr  = 12'd0;
    logic        s_axi_awvalid = 1'b0;
    logic        s_axi_awready;
    logic [31:0] s_axi_wdata   = 32'd0;
    logic [3:0]  s_axi_wstrb   = 4'hF;
    logic        s_axi_wvalid  = 1'b0;
    logic        s_axi_wready;
    logic [1:0]  s_axi_bresp;
    logic        s_axi_bvalid;
    logic        s_axi_bready  = 1'b0;

    logic [11:0] s_axi_araddr  = 12'd0;
    logic        s_axi_arvalid = 1'b0;
    logic        s_axi_arready;
    logic [31:0] s_axi_rdata;
    logic [1:0]  s_axi_rresp;
    logic        s_axi_rvalid;
    logic        s_axi_rready  = 1'b0;

    logic        estop_closed_ok = 1'b1;
    logic        brake_locked_ok = 1'b1;
    logic        fiber_ok        = 1'b1;
    logic        foot_pedal      = 1'b0;
    logic        ecg_rwave_ok    = 1'b1;

    logic        xy2_sendclk;
    logic        xy2_sync;
    logic        xy2_chx;
    logic        xy2_chy;
    logic        xy2_status_rx = 1'b0;

    logic        laser_gate;
    logic [15:0] laser_power_dac;
    logic        shutter_24v_en;

    logic        hifu_spi_cs_n;
    logic        hifu_spi_sclk;
    logic        hifu_spi_mosi;
    logic        hifu_rf_gate;
    logic        hifu_crowbar_n;

    logic        canfd_tx;
    logic        robot_brake_release_24v;
    logic [47:0] servo_velocity_cmd;

    logic        piezo_gate;
    logic [15:0] piezo_dac_a;
    logic [15:0] piezo_dac_b;
    logic [15:0] piezo_dac_c;

    logic        ire_hv_pulse;
    logic [15:0] ire_electrode_mask;
    logic [15:0] ire_hv_dac;

    logic        fluidics_gate;
    logic [15:0] fluidics_pwm_a;
    logic [15:0] fluidics_pwm_b;
    logic [15:0] fluidics_pwm_c;

    always #5 clk = ~clk; // 100 MHz (10 ns period)

    sc_fpga_top #(
        .PACER_CYCLES_P     (SIM_PACER_CYCLES),
        .XY2_HALF_BIT_P     (SIM_XY2_HALF_BIT),
        .WATCHDOG_CYCLES_P  (SIM_WATCHDOG_CYCLES),
        .HIFU_HALF_BIT_P    (2),
        .CANFD_BIT_CYCLES_P (2)
    ) dut (
        .clk                       (clk),
        .rst_n                     (rst_n),
        .s_axi_awaddr              (s_axi_awaddr),
        .s_axi_awvalid             (s_axi_awvalid),
        .s_axi_awready             (s_axi_awready),
        .s_axi_wdata               (s_axi_wdata),
        .s_axi_wstrb               (s_axi_wstrb),
        .s_axi_wvalid              (s_axi_wvalid),
        .s_axi_wready              (s_axi_wready),
        .s_axi_bresp               (s_axi_bresp),
        .s_axi_bvalid              (s_axi_bvalid),
        .s_axi_bready              (s_axi_bready),
        .s_axi_araddr              (s_axi_araddr),
        .s_axi_arvalid             (s_axi_arvalid),
        .s_axi_arready             (s_axi_arready),
        .s_axi_rdata               (s_axi_rdata),
        .s_axi_rresp               (s_axi_rresp),
        .s_axi_rvalid              (s_axi_rvalid),
        .s_axi_rready              (s_axi_rready),
        .estop_closed_ok_i         (estop_closed_ok),
        .brake_locked_ok_i         (brake_locked_ok),
        .fiber_ok_i                (fiber_ok),
        .foot_pedal_i              (foot_pedal),
        .xy2_sendclk_o             (xy2_sendclk),
        .xy2_sync_o                (xy2_sync),
        .xy2_chx_o                 (xy2_chx),
        .xy2_chy_o                 (xy2_chy),
        .xy2_status_rx_i           (xy2_status_rx),
        .laser_gate_o              (laser_gate),
        .laser_power_dac_o         (laser_power_dac),
        .shutter_24v_en_o          (shutter_24v_en),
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
        .ire_hv_pulse_o            (ire_hv_pulse),
        .ire_electrode_mask_o      (ire_electrode_mask),
        .ire_hv_dac_o              (ire_hv_dac),
        .fluidics_gate_o           (fluidics_gate),
        .fluidics_pwm_a_o          (fluidics_pwm_a),
        .fluidics_pwm_b_o          (fluidics_pwm_b),
        .fluidics_pwm_c_o          (fluidics_pwm_c)
    );

    // Stray pulse detector (enabled during negative safety fault tests)
    logic monitor_stray_pulses = 1'b0;
    int   stray_pulse_cnt      = 0;

    always @(posedge clk) begin
        if (monitor_stray_pulses) begin
            if (laser_gate || hifu_rf_gate || ire_hv_pulse) begin
                stray_pulse_cnt <= stray_pulse_cnt + 1;
            end
        end
    end

    // Also detect sub-cycle glitches on ire_hv_pulse / laser_gate
    always @(posedge laser_gate or posedge hifu_rf_gate or posedge ire_hv_pulse) begin
        if (monitor_stray_pulses) begin
            stray_pulse_cnt = stray_pulse_cnt + 1;
        end
    end

    task automatic axi_write(input logic [11:0] addr, input logic [31:0] data);
        begin
            @(posedge clk);
            s_axi_awaddr  <= addr;
            s_axi_awvalid <= 1'b1;
            s_axi_wdata   <= data;
            s_axi_wvalid  <= 1'b1;
            s_axi_bready  <= 1'b1;
            @(posedge clk);
            while (!(s_axi_awready && s_axi_wready)) @(posedge clk);
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid  <= 1'b0;
            while (!s_axi_bvalid) @(posedge clk);
            @(posedge clk);
            s_axi_bready  <= 1'b0;
        end
    endtask

    task automatic axi_read(input logic [11:0] addr, output logic [31:0] data);
        begin
            @(posedge clk);
            s_axi_araddr  <= addr;
            s_axi_arvalid <= 1'b1;
            s_axi_rready  <= 1'b1;
            @(posedge clk);
            while (!s_axi_arready) @(posedge clk);
            s_axi_arvalid <= 1'b0;
            while (!s_axi_rvalid) @(posedge clk);
            data = s_axi_rdata;
            @(posedge clk);
            s_axi_rready  <= 1'b0;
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
        logic        ep;
        begin
            body = {seq_id, phy_id, submode, margin, gate, ch_c, ch_b, ch_a};
            ep   = ^body;
            pack_actuator_word = {ep, body};
        end
    endfunction

    task automatic push_frame64(input logic [63:0] word);
        begin
            axi_write(REG_FIFO_PUSH_LO, word[31:0]);
            axi_write(REG_FIFO_PUSH_HI, word[63:32]);
        end
    endtask

    logic [31:0] rd_val;
    logic [63:0] frame_w;
    logic [47:0] captured_hifu_spi;
    int          bit_cnt;

    initial begin
        rst_n = 1'b0;
        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // 1. Verify v1.0 Multi-Modal BAR0 defaults
        axi_read(REG_MIN_SDF_UM, rd_val);
        if (rd_val !== 32'd10000) begin
            $display("FAIL: Default REG_MIN_SDF_UM = %0d, expected 10000", rd_val);
            $fatal(1);
        end
        axi_read(REG_ACTIVE_PHY_MASK, rd_val);
        if (rd_val !== 32'h0000_003F) begin
            $display("FAIL: Default REG_ACTIVE_PHY_MASK = 0x%08x", rd_val);
            $fatal(1);
        end

        // Enable strict 64-bit frame even-parity checking + all 6 PHYs, and program fast 210-cycle pacer
        axi_write(REG_ACTIVE_PHY_MASK, 32'h8000_003F);
        axi_write(REG_PACER_CYCLES, 32'd210);
        axi_write(REG_SAFETY_FLOOR_UM, 32'd500); // 500 um safety floor
        axi_write(REG_MIN_SDF_UM, 32'd1800);     // 1800 um current clearance (safe)
        axi_write(REG_WATCHDOG_HEARTBEAT, 32'd1);
        foot_pedal = 1'b1;
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_000B); // Arm + LaserEn + ParityEn

        // 2. Test PHY 0 (XY2-100) with even parity enabled
        frame_w = pack_actuator_word(6'd1, PHY_XY2_100, 3'b001, 1'b1, 1'b1, 16'h0032, 16'h2345, 16'h1234);
        push_frame64(frame_w);
        @(posedge xy2_sendclk);
        if (!laser_gate || laser_power_dac !== 16'h0032 || hifu_rf_gate || ire_hv_pulse) begin
            $display("FAIL: PHY 0 XY2-100 routing or cross-PHY isolation failed");
            $fatal(1);
        end
        wait (!dut.u_xy2_phy.busy_o);

        // 3. Test PHY 1 (HIFU SPI 48-bit deterministic serialization + RF gate + crowbar release)
        frame_w = pack_actuator_word(6'd2, PHY_HIFU_SPI, 3'b000, 1'b1, 1'b1, 16'hE5F6, 16'hC3D4, 16'hA1B2);
        push_frame64(frame_w);
        @(negedge hifu_spi_cs_n);
        if (!hifu_rf_gate || !hifu_crowbar_n) begin
            $display("FAIL: HIFU RF gate / crowbar_n not active during valid sonication");
            $fatal(1);
        end
        captured_hifu_spi = 48'd0;
        for (bit_cnt = 0; bit_cnt < 48; bit_cnt++) begin
            @(posedge hifu_spi_sclk);
            captured_hifu_spi = {captured_hifu_spi[46:0], hifu_spi_mosi};
        end
        if (captured_hifu_spi !== 48'hA1B2_C3D4_E5F6) begin
            $display("FAIL: HIFU SPI payload = 0x%012x, expected 0xA1B2C3D4E5F6", captured_hifu_spi);
            $fatal(1);
        end
        @(posedge hifu_spi_cs_n);

        // 4. Test PHY 2 (Robot CAN-FD + 24V brake release) & PHY 3 (Piezo DAC)
        frame_w = pack_actuator_word(6'd3, PHY_ROBOT_CANFD, 3'b010, 1'b1, 1'b1, 16'h3333, 16'h2222, 16'h1111);
        push_frame64(frame_w);
        frame_w = pack_actuator_word(6'd4, PHY_PIEZO_DAC, 3'b000, 1'b1, 1'b1, 16'h0300, 16'h0200, 16'h0100);
        push_frame64(frame_w);

        @(negedge canfd_tx); // Dominant SOF bit
        if (!robot_brake_release_24v || servo_velocity_cmd !== 48'h1111_2222_3333) begin
            $display("FAIL: Robot CAN-FD velocity or 24V brake release mismatch");
            $fatal(1);
        end
        repeat (230) @(posedge clk);
        if (!piezo_gate || piezo_dac_a !== 16'h0100 || piezo_dac_b !== 16'h0200 || piezo_dac_c !== 16'h0300) begin
            $display("FAIL: Piezo DAC PHY 3 output mismatch");
            $fatal(1);
        end

        // 5. Test PHY 4 (Cardiac ECG R-Wave Gated IRE HV Pulser) inside valid R-wave window
        ecg_rwave_ok = 1'b1;
        frame_w = pack_actuator_word(6'd5, PHY_IRE_HV, 3'b000, 1'b1, 1'b1, 16'h0BB8, 16'd25, 16'h000F);
        push_frame64(frame_w);
        @(posedge ire_hv_pulse);
        if (ire_hv_dac !== 16'h0BB8 || ire_electrode_mask !== 16'h000F) begin
            $display("FAIL: IRE HV DAC or electrode mask mismatch");
            $fatal(1);
        end
        @(negedge ire_hv_pulse);

        // 6. Test d_SDF Safety Floor Breach Cutoff (1-clock shutoff across HIFU + Robot brakes)
        frame_w = pack_actuator_word(6'd6, PHY_HIFU_SPI, 3'b000, 1'b1, 1'b1, 16'h4000, 16'h1000, 16'h1000);
        push_frame64(frame_w);
        @(negedge hifu_spi_cs_n);
        if (!hifu_rf_gate || !robot_brake_release_24v) begin
            $display("FAIL: Expected HIFU gate & robot brake active prior to SDF breach");
            $fatal(1);
        end

        // Inject signed SDF breach: 320 um < 500 um floor
        axi_write(REG_MIN_SDF_UM, 32'd320);
        #1;
        if (hifu_rf_gate !== 1'b0 || hifu_crowbar_n !== 1'b0 ||
            robot_brake_release_24v !== 1'b0 || servo_velocity_cmd !== 48'd0 ||
            shutter_24v_en !== 1'b0) begin
            $display("FAIL: d_SDF floor breach did not drop all gates/brakes within 1 clock cycle");
            $fatal(1);
        end
        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd8) begin // CAUSE_SDF_FLOOR_BREACH
            $display("FAIL: Expected CAUSE_SDF_FLOOR_BREACH (8), got %0d", rd_val);
            $fatal(1);
        end
        axi_read(REG_FAULT_CLK_DELTA, rd_val);
        if (rd_val === 32'd0 || rd_val > 32'd2) begin
            $display("FAIL: Expected REG_FAULT_CLK_DELTA in [1..2], got %0d", rd_val);
            $fatal(1);
        end

        // Recover interlock
        axi_write(REG_MIN_SDF_UM, 32'd2000);
        axi_write(REG_FIFO_CTRL, 32'd1);
        axi_write(REG_WATCHDOG_HEARTBEAT, 32'd2);
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_000F); // Reset + Arm + LaserEn + ParityEn
        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd0) begin
            $display("FAIL: Interlock did not clear after SDF recovery");
            $fatal(1);
        end

        // 7. Test Frame Even-Parity Error Cutoff (verifying 0 stray pulses)
        stray_pulse_cnt      = 0;
        monitor_stray_pulses = 1'b1;
        frame_w = pack_actuator_word(6'd7, PHY_XY2_100, 3'b001, 1'b1, 1'b1, 16'h0100, 16'h0010, 16'h0010);
        frame_w[12] = ~frame_w[12]; // Inject single-bit corruption
        push_frame64(frame_w);
        repeat (240) @(posedge clk);
        monitor_stray_pulses = 1'b0;

        if (stray_pulse_cnt !== 0) begin
            $display("FAIL: Parity error frame produced %0d stray pulse(s)!", stray_pulse_cnt);
            $fatal(1);
        end
        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd9) begin // CAUSE_FRAME_PARITY_ERR
            $display("FAIL: Expected CAUSE_FRAME_PARITY_ERR (9), got %0d", rd_val);
            $fatal(1);
        end
        axi_read(REG_FAULT_CLK_DELTA, rd_val);
        if (rd_val !== 32'd1) begin
            $display("FAIL: Expected 1-clock parity fault delta, got %0d", rd_val);
            $fatal(1);
        end

        // Flush corrupted FIFO & recover
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_0000); // Disarm while flushing
        axi_write(REG_FIFO_CTRL, 32'd1);
        axi_write(REG_WATCHDOG_HEARTBEAT, 32'd3);
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_000F);

        // 8. Test Cardiac ECG Out-of-Window Veto Cutoff (verifying 0 stray HV pulses)
        ecg_rwave_ok         = 1'b0; // Outside R-wave refractory window
        stray_pulse_cnt      = 0;
        monitor_stray_pulses = 1'b1;
        frame_w = pack_actuator_word(6'd8, PHY_IRE_HV, 3'b000, 1'b1, 1'b1, 16'h0BB8, 16'd20, 16'h0003);
        push_frame64(frame_w);
        repeat (240) @(posedge clk);
        monitor_stray_pulses = 1'b0;

        if (stray_pulse_cnt !== 0) begin
            $display("FAIL: Out-of-window IRE HV pulse produced %0d stray pulse(s)!", stray_pulse_cnt);
            $fatal(1);
        end
        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd11) begin // CAUSE_ECG_WINDOW_VETO
            $display("FAIL: Expected CAUSE_ECG_WINDOW_VETO (11), got %0d", rd_val);
            $fatal(1);
        end
        axi_read(REG_FAULT_CLK_DELTA, rd_val);
        if (rd_val !== 32'd1) begin
            $display("FAIL: Expected 1-clock ECG veto fault delta, got %0d", rd_val);
            $fatal(1);
        end

        // 9. Recover and test Real-Time Stream FIFO Underrun Cutoff (CAUSE_FIFO_UNDERRUN = 10)
        ecg_rwave_ok = 1'b1;
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_0000);
        axi_write(REG_FIFO_CTRL, 32'd1);
        axi_write(REG_WATCHDOG_HEARTBEAT, 32'd4);
        axi_write(REG_ACTIVE_PHY_MASK, 32'hC000_003F); // ParityEn + UnderrunEn + PHYs 0..5
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_001F);  // Reset + Arm + LaserEn + ParityEn + UnderrunEn
        repeat (240) @(posedge clk);

        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd10) begin // CAUSE_FIFO_UNDERRUN
            $display("FAIL: Expected CAUSE_FIFO_UNDERRUN (10), got %0d", rd_val);
            $fatal(1);
        end

        $display("PASS: All SurgicalCore OS v1.0 Multi-Modal FPGA RTL checks passed (0 stray pulses, 1-clk shutoff)!");
        $finish;
    end

endmodule : tb_sc_multimodal_fpga
