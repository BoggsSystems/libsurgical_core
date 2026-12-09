// Self-checking iverilog testbench for the Stage-8A factory diagnostic
// bitstream top (sc_fpga_diag_fat).
//
//   iverilog -g2012 -o /tmp/tb_diag_fat hardware/rtl/sc_pkg.sv \
//       hardware/rtl/sc_fpga_diag_fat.sv hardware/rtl/tb_sc_fpga_diag_fat.sv
//   vvp /tmp/tb_diag_fat          (exit code 0 = pass, non-zero = fail)
//
// Compile with -DFORCE_FAIL to prove the failure path exits non-zero.
`timescale 1ns/1ps

module tb_sc_fpga_diag_fat;

    localparam int unsigned SHUTTER_GRACE_TB = 32;

    logic        clk = 1'b0;
    logic        rst_n = 1'b0;

    logic [11:0] s_axi_awaddr = 12'd0;
    logic        s_axi_awvalid = 1'b0;
    logic        s_axi_awready;
    logic [31:0] s_axi_wdata = 32'd0;
    logic [3:0]  s_axi_wstrb = 4'hF;
    logic        s_axi_wvalid = 1'b0;
    logic        s_axi_wready;
    logic [1:0]  s_axi_bresp;
    logic        s_axi_bvalid;
    logic        s_axi_bready = 1'b0;
    logic [11:0] s_axi_araddr = 12'd0;
    logic        s_axi_arvalid = 1'b0;
    logic        s_axi_arready;
    logic [31:0] s_axi_rdata;
    logic [1:0]  s_axi_rresp;
    logic        s_axi_rvalid;
    logic        s_axi_rready = 1'b0;

    logic        estop_closed_ok = 1'b1;
    logic        fault_inject    = 1'b0;
    logic        shutter_stuck   = 1'b0;
    logic        shutter_closed_sensor;
    logic [5:0]  phy_lb_tx;
    logic [5:0]  phy_lb_rx;
    logic [5:0]  lb_break_mask = 6'd0;   // groups whose rx is stuck at 0
    logic [5:0]  actuation_en;
    logic        shutter_24v_en;
    logic        pacer_tick;
    logic        saf01_fault_latched;

    // Board model: loopback wiring (rx = tx except broken groups) and a
    // shutter that closes as soon as the 24 V solenoid is released.
    assign phy_lb_rx = phy_lb_tx & ~lb_break_mask;
    assign shutter_closed_sensor = shutter_stuck ? 1'b0 : !shutter_24v_en;

    always #5 clk = ~clk; // 100 MHz

    sc_fpga_diag_fat #(
        .SHUTTER_GRACE_P (SHUTTER_GRACE_TB)
    ) dut (
        .clk                     (clk),
        .rst_n                   (rst_n),
        .s_axi_awaddr            (s_axi_awaddr),
        .s_axi_awvalid           (s_axi_awvalid),
        .s_axi_awready           (s_axi_awready),
        .s_axi_wdata             (s_axi_wdata),
        .s_axi_wstrb             (s_axi_wstrb),
        .s_axi_wvalid            (s_axi_wvalid),
        .s_axi_wready            (s_axi_wready),
        .s_axi_bresp             (s_axi_bresp),
        .s_axi_bvalid            (s_axi_bvalid),
        .s_axi_bready            (s_axi_bready),
        .s_axi_araddr            (s_axi_araddr),
        .s_axi_arvalid           (s_axi_arvalid),
        .s_axi_arready           (s_axi_arready),
        .s_axi_rdata             (s_axi_rdata),
        .s_axi_rresp             (s_axi_rresp),
        .s_axi_rvalid            (s_axi_rvalid),
        .s_axi_rready            (s_axi_rready),
        .estop_closed_ok_i       (estop_closed_ok),
        .shutter_closed_sensor_i (shutter_closed_sensor),
        .fault_inject_i          (fault_inject),
        .phy_lb_tx_o             (phy_lb_tx),
        .phy_lb_rx_i             (phy_lb_rx),
        .actuation_en_o          (actuation_en),
        .shutter_24v_en_o        (shutter_24v_en),
        .pacer_tick_o            (pacer_tick),
        .saf01_fault_latched_o   (saf01_fault_latched)
    );

    // Free-running cycle counter (posedges)
    longint unsigned cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    int checks = 0;

    task automatic check(input bit cond, input string msg);
        checks++;
        if (!cond) begin
            $display("FAIL [%0d] %s (t=%0t)", checks, msg, $time);
            $fatal(1);
        end
    endtask

    task automatic check_eq(input logic [31:0] got, input logic [31:0] exp, input string msg);
        checks++;
        if (got !== exp) begin
            $display("FAIL [%0d] %s: got 0x%08h expected 0x%08h (t=%0t)", checks, msg, got, exp, $time);
            $fatal(1);
        end
    endtask

    task automatic step(input int n);
        repeat (n) @(negedge clk);
    endtask

    // AXI4-Lite master: handshakes are evaluated on the stable pre-edge
    // (negedge) values, then the posedge commits them.
    task automatic axi_write(input logic [11:0] addr, input logic [31:0] data);
        bit aw_hs, w_hs, b_hs;
        bit done;
        int guard;
        @(negedge clk);
        s_axi_awaddr  = addr;
        s_axi_awvalid = 1'b1;
        s_axi_wdata   = data;
        s_axi_wvalid  = 1'b1;
        s_axi_bready  = 1'b1;
        done = 1'b0;
        for (guard = 0; guard < 32 && !done; guard++) begin
            aw_hs = s_axi_awvalid && s_axi_awready;
            w_hs  = s_axi_wvalid  && s_axi_wready;
            b_hs  = s_axi_bvalid  && s_axi_bready;
            @(posedge clk);
            @(negedge clk);
            if (aw_hs) s_axi_awvalid = 1'b0;
            if (w_hs)  s_axi_wvalid  = 1'b0;
            if (b_hs) begin
                s_axi_bready = 1'b0;
                if (s_axi_bresp != 2'b00) begin
                    $display("FAIL bresp != OKAY");
                    $fatal(1);
                end
                done = 1'b1;
            end
        end
        if (!done) begin
            $display("FAIL axi_write timeout addr=0x%03h", addr);
            $fatal(1);
        end
    endtask

    task automatic axi_read(input logic [11:0] addr, output logic [31:0] data);
        bit ar_hs, r_hs;
        bit done;
        int guard;
        @(negedge clk);
        s_axi_araddr  = addr;
        s_axi_arvalid = 1'b1;
        s_axi_rready  = 1'b1;
        done = 1'b0;
        data = 32'hX;
        for (guard = 0; guard < 32 && !done; guard++) begin
            ar_hs = s_axi_arvalid && s_axi_arready;
            r_hs  = s_axi_rvalid  && s_axi_rready;
            if (r_hs) data = s_axi_rdata;
            @(posedge clk);
            @(negedge clk);
            if (ar_hs) s_axi_arvalid = 1'b0;
            if (r_hs) begin
                s_axi_rready = 1'b0;
                done = 1'b1;
            end
        end
        if (!done) begin
            $display("FAIL axi_read timeout addr=0x%03h", addr);
            $fatal(1);
        end
    endtask

    task automatic expect_reg(input logic [11:0] addr, input logic [31:0] exp, input string msg);
        logic [31:0] v;
        axi_read(addr, v);
        check_eq(v, exp, msg);
    endtask

    // Count posedges from a fault stimulus (applied at negedge) until all
    // actuation outputs are low.
    task automatic count_cutoff(output int edges);
        edges = 0;
        while ((actuation_en != 6'd0 || shutter_24v_en) && edges < 64) begin
            @(posedge clk);
            #1;
            edges++;
        end
    endtask

    // Register offsets
    localparam logic [11:0] A_MAGIC   = 12'h000;
    localparam logic [11:0] A_VER     = 12'h004;
    localparam logic [11:0] A_SYSCTL  = 12'h008;
    localparam logic [11:0] A_STATUS  = 12'h00C;
    localparam logic [11:0] A_SHUT    = 12'h010;
    localparam logic [11:0] A_CAUSE   = 12'h018;
    localparam logic [11:0] A_ESTOP   = 12'h028;
    localparam logic [11:0] A_PHYMASK = 12'h084;
    localparam logic [11:0] A_DELTA   = 12'h088;
    localparam logic [11:0] A_DNA_LO  = 12'h08C;
    localparam logic [11:0] A_DNA_HI  = 12'h090;
    localparam logic [11:0] A_CRCCTL  = 12'h094;
    localparam logic [11:0] A_CRCPUSH = 12'h098;
    localparam logic [11:0] A_CRCRES  = 12'h09C;
    localparam logic [11:0] A_FRAMES  = 12'h0A0;
    localparam logic [11:0] A_LB      = 12'h0A4;
    localparam logic [11:0] A_PTICKS  = 12'h0A8;
    localparam logic [11:0] A_PPERIOD = 12'h0AC;

    logic [31:0] v, v2;
    int          edges;
    longint unsigned t_prev, t_now;
    int          toggles [6];
    logic [5:0]  tx_prev;

    initial begin
        // ---------------- reset ----------------
        step(4);
        rst_n = 1'b1;
        step(20);

`ifdef FORCE_FAIL
        check(1'b0, "FORCE_FAIL defined: deliberate failure to prove non-zero exit");
`endif

        // ---------------- identity ----------------
        expect_reg(A_MAGIC, 32'h5343_4F52, "magic");
        expect_reg(A_VER,   32'h8A01_0000, "diag version");
        expect_reg(12'h3F0, 32'hDEAD_BEEF, "unmapped address reads 0xDEADBEEF");
        expect_reg(A_PPERIOD, 32'd5000,    "pacer period register");
        check(actuation_en == 6'd0 && !shutter_24v_en, "actuation off after reset");
        check(!saf01_fault_latched, "SAF-01 not latched after reset");

        // ---------------- DNA ----------------
        expect_reg(A_DNA_LO, 32'hD5E6_F789, "DNA_LO");
        expect_reg(A_DNA_HI, 32'h81A2_B3C4, "DNA_HI (valid | dna[56:32])");

        // ---------------- CRC-32 ----------------
        // zlib.crc32(b"abcdefghijklmnop") = 0x943AC093
        axi_write(A_CRCCTL, (32'd4 << 16) | 32'd1);
        expect_reg(A_CRCCTL, 32'h0000_0000, "CRC ctrl after start");
        axi_write(A_CRCPUSH, 32'h6463_6261);
        axi_write(A_CRCPUSH, 32'h6867_6665);
        axi_write(A_CRCPUSH, 32'h6C6B_6A69);
        expect_reg(A_FRAMES, 32'd0, "frame count before last word");
        axi_write(A_CRCPUSH, 32'h706F_6E6D);
        expect_reg(A_CRCCTL, 32'h0001_0004, "CRC ctrl: done + 4 words");
        expect_reg(A_CRCRES, 32'h943A_C093, "CRC-32 abcdefghijklmnop");
        expect_reg(A_FRAMES, 32'd1, "frame count after frame 1");
        // zlib.crc32(b"abcdefgh") = 0xAEEF2A50
        axi_write(A_CRCCTL, (32'd2 << 16) | 32'd1);
        expect_reg(A_CRCRES, 32'h0000_0000, "CRC result after seed (~0xFFFFFFFF)");
        axi_write(A_CRCPUSH, 32'h6463_6261);
        axi_write(A_CRCPUSH, 32'h6867_6665);
        expect_reg(A_CRCRES, 32'hAEEF_2A50, "CRC-32 abcdefgh");
        expect_reg(A_FRAMES, 32'd2, "frame count after frame 2");
        axi_write(A_CRCPUSH, 32'h0000_0000);
        expect_reg(A_FRAMES, 32'd2, "extra push after done does not count a frame");
        expect_reg(A_CRCCTL, 32'h0001_0003, "CRC ctrl: 3 words pushed, done");

        // ---------------- Pacer ----------------
        axi_read(A_PTICKS, v);
        @(posedge pacer_tick);
        t_prev = cyc;
        @(posedge pacer_tick);
        t_now = cyc;
        check_eq(32'(t_now - t_prev), 32'd5000, "pacer period #1 (cycles)");
        t_prev = t_now;
        @(posedge pacer_tick);
        t_now = cyc;
        check_eq(32'(t_now - t_prev), 32'd5000, "pacer period #2 (cycles)");
        @(negedge clk);
        check(pacer_tick, "pacer tick high during its cycle");
        @(negedge clk);
        check(!pacer_tick, "pacer tick is a single-cycle pulse");
        axi_read(A_PTICKS, v2);
        check_eq(v2 - v, 32'd3, "pacer tick counter advanced by 3");

        // ---------------- PHY loopback ----------------
        axi_write(A_PHYMASK, 32'h3F);
        expect_reg(A_PHYMASK, 32'h3F, "PHY mask readback");
        for (int g = 0; g < 6; g++) toggles[g] = 0;
        tx_prev = phy_lb_tx;
        repeat (300) begin
            @(negedge clk);
            for (int g = 0; g < 6; g++) if (phy_lb_tx[g] != tx_prev[g]) toggles[g]++;
            tx_prev = phy_lb_tx;
        end
        for (int g = 0; g < 6; g++) check(toggles[g] > 20, $sformatf("PHY group %0d tx toggles", g));
        axi_read(A_LB, v);
        check_eq(v & 32'h0000_3F3F, 32'h0000_003F, "loopback: all 6 groups PASS, no mismatch");
        check(v[31:16] >= 16'd256, "loopback sample count >= 256");
        // Break group 3 (rx stuck at 0)
        lb_break_mask = 6'b001000;
        axi_write(A_LB, 32'h0000_3F00);   // W1C mismatches + restart
        step(300);
        axi_read(A_LB, v);
        check_eq(v & 32'h0000_3F3F, 32'h0000_0837, "loopback: group 3 mismatch, others PASS");
        // W1C cannot hide a persistent break
        axi_write(A_LB, 32'h0000_0800);
        step(300);
        axi_read(A_LB, v);
        check_eq(v & 32'h0000_3F00, 32'h0000_0800, "loopback: group 3 mismatch re-detected after W1C");
        // Disable group 3 -> remaining groups pass
        axi_write(A_PHYMASK, 32'h37);
        step(300);
        axi_read(A_LB, v);
        check_eq(v & 32'h0000_3F3F, 32'h0000_0037, "loopback: group 3 masked out");
        check(phy_lb_tx[3] == 1'b0, "disabled group tx held low");
        lb_break_mask = 6'd0;
        axi_write(A_PHYMASK, 32'h3F);
        step(300);
        axi_read(A_LB, v);
        check_eq(v & 32'h0000_3F3F, 32'h0000_003F, "loopback: restored all PASS");

        // ---------------- SAF-01 via generic fault pin ----------------
        axi_write(A_SYSCTL, 32'h1);
        step(3);
        check(actuation_en == 6'h3F && shutter_24v_en, "armed: actuation + shutter enabled");
        // arm | shutter_en | interlock_ok | estop_ok | dna_valid | crc_done
        expect_reg(A_STATUS, 32'h0000_0197, "status armed");
        @(negedge clk);
        fault_inject = 1'b1;
        count_cutoff(edges);
        $display("INFO fault_inject pin->cutoff edges = %0d", edges);
        check(edges >= 1 && edges <= 2, $sformatf("fault_inject cutoff within 2 edges (got %0d)", edges));
        check(saf01_fault_latched, "SAF-01 latched on fault_inject");
        step(3);
        axi_read(A_DELTA, v);
        $display("INFO FAULT_CLK_DELTA (fault_inject) = %0d", v);
        check(v >= 1 && v <= 2, $sformatf("FAULT_CLK_DELTA in 1..2 (got %0d)", v));
        expect_reg(A_CAUSE, 32'hF, "cause = generic fault inject");
        expect_reg(A_SYSCTL, 32'h0, "arm auto-cleared by fault");
        // Re-arm attempt while latched must not enable
        axi_write(A_SYSCTL, 32'h1);
        step(3);
        check(actuation_en == 6'd0 && !shutter_24v_en, "re-arm blocked while fault pin asserted");
        // Reset while pin still asserted -> stays latched
        axi_write(A_SYSCTL, 32'h4);
        step(3);
        check(saf01_fault_latched, "SAF-01 reset refused while fault pin asserted");
        fault_inject = 1'b0;
        step(3);
        check(saf01_fault_latched, "SAF-01 stays latched after pin release until reset");
        axi_write(A_SYSCTL, 32'h4);
        step(2);
        check(!saf01_fault_latched, "SAF-01 cleared by SYSTEM_CONTROL[2] when healthy");
        expect_reg(A_CAUSE, 32'h0, "cause cleared");
        axi_write(A_SYSCTL, 32'h1);
        step(3);
        check(actuation_en == 6'h3F && shutter_24v_en, "re-armed after reset");
        // Normal disarm with healthy shutter must NOT trip
        axi_write(A_SYSCTL, 32'h0);
        step(SHUTTER_GRACE_TB * 4);
        check(!saf01_fault_latched && actuation_en == 6'd0, "healthy disarm does not trip shutter fault");
        expect_reg(A_SHUT, 32'h0, "shutter latch clear after healthy disarm");

        // ---------------- E-Stop ----------------
        axi_write(A_PHYMASK, 32'h15);
        axi_write(A_SYSCTL, 32'h1);
        step(3);
        check(actuation_en == 6'h15 && shutter_24v_en, "actuation enables follow PHY mask");
        @(negedge clk);
        estop_closed_ok = 1'b0;
        count_cutoff(edges);
        check(edges >= 1 && edges <= 2, $sformatf("E-Stop cutoff within 2 edges (got %0d)", edges));
        step(3);
        axi_read(A_DELTA, v);
        check(v >= 1 && v <= 2, $sformatf("FAULT_CLK_DELTA (E-Stop) in 1..2 (got %0d)", v));
        expect_reg(A_ESTOP, 32'h1, "E-Stop latch set");
        expect_reg(A_CAUSE, 32'h1, "cause = E-Stop");
        axi_write(A_ESTOP, 32'h1);
        expect_reg(A_ESTOP, 32'h1, "E-Stop W1C refused while loop open");
        axi_write(A_SYSCTL, 32'h4);
        step(2);
        check(saf01_fault_latched, "SAF-01 reset refused while E-Stop open");
        estop_closed_ok = 1'b1;
        step(3);
        expect_reg(A_ESTOP, 32'h1, "E-Stop latch sticky after release");
        axi_write(A_ESTOP, 32'h1);
        expect_reg(A_ESTOP, 32'h0, "E-Stop W1C clears after release");
        axi_write(A_SYSCTL, 32'h4);
        step(2);
        check(!saf01_fault_latched, "SAF-01 cleared after E-Stop release");
        axi_write(A_PHYMASK, 32'h3F);

        // ---------------- Shutter stuck ----------------
        axi_write(A_SYSCTL, 32'h1);
        step(3);
        check(shutter_24v_en, "armed for shutter test");
        shutter_stuck = 1'b1;          // sensor reports open (normal while energised)
        step(SHUTTER_GRACE_TB * 2);
        check(!saf01_fault_latched, "open sensor while energised is not a fault");
        axi_write(A_SYSCTL, 32'h0);    // de-energise; shutter fails to close
        step(SHUTTER_GRACE_TB + 8);
        check(saf01_fault_latched, "shutter stuck-open latches SAF-01 after grace");
        expect_reg(A_SHUT, 32'h1, "shutter latch set");
        expect_reg(A_CAUSE, 32'h7, "cause = shutter stuck open");
        axi_write(A_SHUT, 32'h1);
        expect_reg(A_SHUT, 32'h1, "shutter W1C refused while still stuck");
        axi_write(A_SYSCTL, 32'h4);
        step(2);
        check(saf01_fault_latched, "SAF-01 reset refused while shutter stuck");
        shutter_stuck = 1'b0;
        step(4);
        axi_write(A_SHUT, 32'h1);
        expect_reg(A_SHUT, 32'h0, "shutter W1C clears after sensor closes");
        axi_write(A_SYSCTL, 32'h4);
        step(2);
        check(!saf01_fault_latched, "SAF-01 cleared after shutter recovered");
        axi_read(A_STATUS, v);
        check(v[2] == 1'b1 && v[3] == 1'b0 && v[9] == 1'b0, "status: interlock OK, no fault");

        $display("TB_SC_FPGA_DIAG_FAT: ALL %0d CHECKS PASSED", checks);
        $finish;
    end

    // Global watchdog
    initial begin
        #5ms;
        $display("FAIL global timeout");
        $fatal(1);
    end

endmodule : tb_sc_fpga_diag_fat
