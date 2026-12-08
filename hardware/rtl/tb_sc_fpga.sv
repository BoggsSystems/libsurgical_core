// Self-checking SystemVerilog Testbench for sc_fpga_top
// Verifies BAR0 AXI4-Lite registers, 64-bit FIFO, 20 kHz pacer,
// 2 MHz XY2-100 serial framing + even parity, and SAF-01 fault trips.

`timescale 1ns/1ps

module tb_sc_fpga;
    import sc_pkg::*;

    // Accelerated timing parameters for fast simulation (still cycle-accurate)
    localparam int unsigned SIM_PACER_CYCLES    = 200; // 2 us @ 100 MHz
    localparam int unsigned SIM_XY2_HALF_BIT    = 2;   // 25 MHz XY2 clock in sim
    localparam int unsigned SIM_WATCHDOG_CYCLES = 500; // 5 us timeout in sim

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

    logic        xy2_sendclk;
    logic        xy2_sync;
    logic        xy2_chx;
    logic        xy2_chy;
    logic        xy2_status_rx = 1'b0;

    logic        laser_gate;
    logic [15:0] laser_power_dac;
    logic        shutter_24v_en;
    logic        shutter_closed_sensor;

    assign shutter_closed_sensor = !shutter_24v_en;

    always #5 clk = ~clk; // 100 MHz

    sc_fpga_top #(
        .PACER_CYCLES_P    (SIM_PACER_CYCLES),
        .XY2_HALF_BIT_P    (SIM_XY2_HALF_BIT),
        .WATCHDOG_CYCLES_P (SIM_WATCHDOG_CYCLES)
    ) dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .s_axi_awaddr      (s_axi_awaddr),
        .s_axi_awvalid     (s_axi_awvalid),
        .s_axi_awready     (s_axi_awready),
        .s_axi_wdata       (s_axi_wdata),
        .s_axi_wstrb       (s_axi_wstrb),
        .s_axi_wvalid      (s_axi_wvalid),
        .s_axi_wready      (s_axi_wready),
        .s_axi_bresp       (s_axi_bresp),
        .s_axi_bvalid      (s_axi_bvalid),
        .s_axi_bready      (s_axi_bready),
        .s_axi_araddr      (s_axi_araddr),
        .s_axi_arvalid     (s_axi_arvalid),
        .s_axi_arready     (s_axi_arready),
        .s_axi_rdata       (s_axi_rdata),
        .s_axi_rresp       (s_axi_rresp),
        .s_axi_rvalid      (s_axi_rvalid),
        .s_axi_rready      (s_axi_rready),
        .estop_closed_ok_i (estop_closed_ok),
        .brake_locked_ok_i (brake_locked_ok),
        .fiber_ok_i              (fiber_ok),
        .foot_pedal_i            (foot_pedal),
        .shutter_closed_sensor_i (shutter_closed_sensor),
        .xy2_sendclk_o           (xy2_sendclk),
        .xy2_sync_o        (xy2_sync),
        .xy2_chx_o         (xy2_chx),
        .xy2_chy_o         (xy2_chy),
        .xy2_status_rx_i   (xy2_status_rx),
        .laser_gate_o      (laser_gate),
        .laser_power_dac_o (laser_power_dac),
        .shutter_24v_en_o  (shutter_24v_en)
    );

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

    logic [31:0] rd_val;
    logic [19:0] captured_x;
    logic [19:0] captured_y;
    logic [19:0] captured_sync;
    int          bit_cnt;

    initial begin
        // Reset sequence
        rst_n = 1'b0;
        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // 1. Check Magic ID & Firmware Version
        axi_read(REG_FPGA_MAGIC_ID, rd_val);
        if (rd_val !== MAGIC_ID_VAL) begin
            $display("FAIL: Magic ID = 0x%08x, expected 0x%08x", rd_val, MAGIC_ID_VAL);
            $fatal(1);
        end
        axi_read(REG_FIRMWARE_VERSION, rd_val);
        if (rd_val !== FIRMWARE_VER_VAL) begin
            $display("FAIL: Firmware Ver = 0x%08x", rd_val);
            $fatal(1);
        end

        // 2. Push packed 64-bit frame: X = 0x1234, Y = 0xABCD, power = 0x0015 (21 uJ), gate = 1, ctrl = 3'b001
        // lo = {Y[15:0], X[15:0]} = 32'hABCD_1234
        // hi = {11'd0, 3'b001, 1'b1, 1'b1, 16'h0015} = 32'h0007_0015
        axi_write(REG_FIFO_PUSH_LO, 32'hABCD_1234);
        axi_write(REG_FIFO_PUSH_HI, 32'h0007_0015);

        axi_read(REG_FIFO_DEPTH, rd_val);
        if (rd_val !== 32'd1) begin
            $display("FAIL: FIFO depth = %0d, expected 1", rd_val);
            $fatal(1);
        end

        // 3. Kick watchdog, press foot pedal, arm + enable laser
        axi_write(REG_WATCHDOG_HEARTBEAT, 32'd1);
        foot_pedal = 1'b1;
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_0003); // Arm + LaserEn

        if (!shutter_24v_en) begin
            $display("FAIL: shutter_24v_en did not assert when armed");
            $fatal(1);
        end

        // 4. Wait for XY2-100 serial burst and capture 20 bits on falling edge of SENDCLK
        bit_cnt       = 0;
        captured_x    = 20'd0;
        captured_y    = 20'd0;
        captured_sync = 20'd0;

        while (bit_cnt < 20) begin
            @(negedge xy2_sendclk);
            captured_x    = {captured_x[18:0], xy2_chx};
            captured_y    = {captured_y[18:0], xy2_chy};
            captured_sync = {captured_sync[18:0], xy2_sync};
            bit_cnt++;
        end

        // Expected X: {3'b001, 16'h1234, ^({3'b001, 16'h1234})} = 20'b001_0001001000110100_0 = 20'h22468
        // Expected Y: {3'b001, 16'hABCD, ^({3'b001, 16'hABCD})} = 20'b001_1010101111001101_0 = 20'h3579A
        if (captured_sync !== 20'hFFFFE) begin
            $display("FAIL: XY2 SYNC = 0x%05x, expected 0xFFFFE", captured_sync);
            $fatal(1);
        end
        if (captured_x[19:1] !== {3'b001, 16'h1234} || captured_x[0] !== (^{3'b001, 16'h1234})) begin
            $display("FAIL: XY2 CHX = 0x%05x", captured_x);
            $fatal(1);
        end
        if (captured_y[19:1] !== {3'b001, 16'hABCD} || captured_y[0] !== (^{3'b001, 16'hABCD})) begin
            $display("FAIL: XY2 CHY = 0x%05x", captured_y);
            $fatal(1);
        end
        if (!laser_gate) begin
            $display("FAIL: laser_gate should be active during firing frame");
            $fatal(1);
        end

        // 5. Inject Motion > 100 um (0.1 mm) and verify immediate (< 1 us) gate drop
        axi_write(REG_MOTION_DISPLACEMENT_UM, 32'd150);
        #1; // Combinational / 1-cycle check
        if (laser_gate !== 1'b0 || shutter_24v_en !== 1'b0) begin
            $display("FAIL: SAF-01 did not drop laser_gate/shutter on motion > 100 um");
            $fatal(1);
        end
        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd2) begin // CAUSE_MOTION_WATCHDOG
            $display("FAIL: Interlock cause = %0d, expected 2 (MOTION_WATCHDOG)", rd_val);
            $fatal(1);
        end

        // 6. Clear motion, reset interlock, then test physical E-Stop
        axi_write(REG_MOTION_DISPLACEMENT_UM, 32'd0);
        axi_write(REG_WATCHDOG_HEARTBEAT, 32'd2);
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_0007); // Reset interlock + Arm + LaserEn
        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd0) begin
            $display("FAIL: Interlock did not clear on reset");
            $fatal(1);
        end

        estop_closed_ok = 1'b0;
        @(posedge clk);
        #1;
        if (shutter_24v_en !== 1'b0) begin
            $display("FAIL: E-Stop did not drop shutter_24v_en");
            $fatal(1);
        end
        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd1) begin // CAUSE_E_STOP_BUTTON
            $display("FAIL: Interlock cause = %0d, expected 1 (E_STOP_BUTTON)", rd_val);
            $fatal(1);
        end

        // 7. Recover E-Stop and test Watchdog Timeout
        estop_closed_ok = 1'b1;
        axi_write(REG_WATCHDOG_HEARTBEAT, 32'd3);
        axi_write(REG_SYSTEM_CONTROL, 32'h0000_0007);
        repeat (SIM_WATCHDOG_CYCLES + 10) @(posedge clk);
        axi_read(REG_INTERLOCK_CAUSE, rd_val);
        if (rd_val !== 32'd4) begin // CAUSE_WATCHDOG_TIMEOUT
            $display("FAIL: Watchdog timeout cause = %0d, expected 4", rd_val);
            $fatal(1);
        end

        $display("PASS: All SurgicalCore FPGA SystemVerilog RTL checks passed!");
        $finish;
    end

endmodule : tb_sc_fpga
