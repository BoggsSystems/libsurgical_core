// =============================================================================
// tb_sc_artix7_pcie_top.sv - Icarus Verilog self-checking suite for the SC-200 REV 2.2
// Artix-7 physical top (sc_artix7_pcie_top.sv) with the simulation-only pcie_7x_0 Gen2 model.
//
// Drives real 64-bit AXI4-Stream PCIe TLPs from a Root-Complex BFM:
//   MWr (posted) / MRd -> pcie_7x_0 sim (BAR0 decode) -> sc_pcie_axi_bridge (125 MHz -> 100 MHz
//   Gray-coded CDC) -> sc_fpga_top AXI4-Lite BAR0 -> CplD back to the Root Complex.
// Checks: Gen2 5.0 GT/s x4 link status, magic/version, DNA_PORT 0x08C/0x090, MWr read-back,
//         BAR0-miss Unsupported Request, BAR0 ingress parity trip (CAUSE_FRAME_PARITY_ERR) with
//         FIFO rejection, SAF-01 MSI on E-Stop, per-PHY dispatch strobe at the 20 kHz pacer.
// Compile: iverilog -g2012 -DSC200_PCIE_SIM -DSIMULATION <rtl...> pcie_7x_0_sim_stub.sv
//          sc_artix7_pcie_top.sv tb_sc_artix7_pcie_top.sv
// =============================================================================
`timescale 1ns/1ps

module tb_sc_artix7_pcie_top;
    import sc_pkg::*;

    localparam logic [31:0] BAR0 = 32'hF000_0000;

    logic sclk = 1'b0;
    logic pclk = 1'b0;
    always #5 sclk = ~sclk;                 // 100 MHz sys_clk + HCSL REFCLK
    initial begin
        #1.3;
        forever #4 pclk = ~pclk;            // 125 MHz pcie_user_clk (asynchronous phase)
    end

    logic perst_n = 1'b0;
    logic estop_ok = 1'b1, brake_ok = 1'b1, fiber_ok = 1'b1, foot_pedal = 1'b0, ecg_ok = 1'b1;
    logic shutter_24v_en, shutter_closed;
    assign shutter_closed = !shutter_24v_en;

    logic [63:0] rq_tdata = '0;
    logic [7:0]  rq_tkeep = '0;
    logic        rq_tlast = 1'b0, rq_tvalid = 1'b0;
    logic        rq_tready;
    logic [63:0] cpl_tdata;
    logic [7:0]  cpl_tkeep;
    logic        cpl_tlast, cpl_tvalid;
    logic        ep_idle;
    logic [3:0]  lnk_cls;
    logic [5:0]  lnk_nlw;
    logic [31:0] msi_count, ur_count;
    logic [5:0]  phy_dispatch;
    logic        led_link, led_fault;

    logic [3:0] tx_p, tx_n;
    logic xy2_clk_p, xy2_clk_n, xy2_sync_p, xy2_sync_n, xy2_chx_p, xy2_chx_n, xy2_chy_p, xy2_chy_n;
    logic laser_gate, aiming;
    logic hifu_cs_n, hifu_sclk, hifu_mosi, hifu_rf, hifu_crowbar_n;
    logic canfd_tx, brake_rel;
    logic piezo_gate, piezo_sclk, piezo_sync_n, piezo_sdin;
    logic ire_pulse;
    logic [3:0] ire_bank;
    logic fl_gate, fl_a, fl_b, fl_c;

    sc_artix7_pcie_top #(.PCIE_LINK_WIDTH(4)) dut (
        .sys_clk_100m_p (sclk), .sys_clk_100m_n (~sclk),
        .pcie_refclk_100m_p (sclk), .pcie_refclk_100m_n (~sclk),
        .pcie_perst_n (perst_n),
        .pcie_rx_p (4'b0000), .pcie_rx_n (4'b1111), .pcie_tx_p (tx_p), .pcie_tx_n (tx_n),
        .estop_closed_ok_i (estop_ok), .brake_locked_ok_i (brake_ok), .fiber_ok_i (fiber_ok),
        .foot_pedal_i (foot_pedal), .shutter_closed_sensor_i (shutter_closed), .ecg_rwave_ok_i (ecg_ok),
        .xy2_sendclk_p (xy2_clk_p), .xy2_sendclk_n (xy2_clk_n), .xy2_sync_p (xy2_sync_p), .xy2_sync_n (xy2_sync_n),
        .xy2_chx_p (xy2_chx_p), .xy2_chx_n (xy2_chx_n), .xy2_chy_p (xy2_chy_p), .xy2_chy_n (xy2_chy_n),
        .xy2_status_rx_p (1'b0), .xy2_status_rx_n (1'b1),
        .laser_gate_o (laser_gate), .shutter_24v_en_o (shutter_24v_en), .aiming_beam_en_o (aiming),
        .hifu_spi_cs_n_o (hifu_cs_n), .hifu_spi_sclk_o (hifu_sclk), .hifu_spi_mosi_o (hifu_mosi),
        .hifu_rf_gate_o (hifu_rf), .hifu_crowbar_n_o (hifu_crowbar_n),
        .canfd_tx_o (canfd_tx), .robot_brake_release_24v_o (brake_rel),
        .piezo_gate_o (piezo_gate), .piezo_dac_sclk_o (piezo_sclk), .piezo_dac_sync_n_o (piezo_sync_n),
        .piezo_dac_sdin_o (piezo_sdin),
        .ire_hv_pulse_o (ire_pulse), .ire_electrode_bank_o (ire_bank),
        .fluidics_gate_o (fl_gate), .fluidics_pwm_pin_a_o (fl_a), .fluidics_pwm_pin_b_o (fl_b),
        .fluidics_pwm_pin_c_o (fl_c),
        .sim_pcie_user_clk_i (pclk),
        .sim_rc_req_tdata (rq_tdata), .sim_rc_req_tkeep (rq_tkeep), .sim_rc_req_tlast (rq_tlast),
        .sim_rc_req_tvalid (rq_tvalid), .sim_rc_req_tready (rq_tready),
        .sim_rc_cpl_tdata (cpl_tdata), .sim_rc_cpl_tkeep (cpl_tkeep), .sim_rc_cpl_tlast (cpl_tlast),
        .sim_rc_cpl_tvalid (cpl_tvalid), .sim_rc_cpl_tready (1'b1),
        .sim_ep_idle_o (ep_idle), .sim_lnksta_cls_o (lnk_cls), .sim_lnksta_nlw_o (lnk_nlw),
        .sim_msi_count_o (msi_count), .sim_ur_count_o (ur_count), .sim_phy_dispatch_o (phy_dispatch),
        .led_pcie_link_up_o (led_link), .led_saf01_fault_o (led_fault)
    );

    // Per-PHY dispatch counters (sampled on sys_clk)
    integer dispatch_cnt [6];
    initial for (int i = 0; i < 6; i++) dispatch_cnt[i] = 0;
    always @(posedge sclk) begin
        for (int i = 0; i < 6; i++) if (phy_dispatch[i]) dispatch_cnt[i] = dispatch_cnt[i] + 1;
    end

    integer checks = 0;
    integer fails  = 0;
    logic [7:0] tag = 8'd0;
    integer     last_cpl_status;

    task automatic check(input logic cond, input string msg);
        checks = checks + 1;
        if (!cond) begin
            fails = fails + 1;
            $display("FAIL [%0d] %s (t=%0t)", checks, msg, $time);
        end
    endtask

    task automatic check_eq(input logic [31:0] got, input logic [31:0] exp, input string msg);
        checks = checks + 1;
        if (got !== exp) begin
            fails = fails + 1;
            $display("FAIL [%0d] %s: got 0x%08h expected 0x%08h (t=%0t)", checks, msg, got, exp, $time);
        end
    endtask

    task automatic send_beat(input logic [63:0] d, input logic [7:0] k, input logic l);
        logic rdy;
        logic done;
        integer guard;
        begin
            @(negedge pclk);
            rq_tdata = d; rq_tkeep = k; rq_tlast = l; rq_tvalid = 1'b1;
            guard = 0;
            done  = 1'b0;
            while (!done) begin
                rdy = rq_tready;          // registered EP state: stable between edges
                @(posedge pclk);
                if (rdy) begin
                    done = 1'b1;
                end else begin
                    guard = guard + 1;
                    if (guard > 4000) begin
                        $display("FAIL request tready timeout");
                        fails = fails + 1;
                        done  = 1'b1;
                    end else begin
                        @(negedge pclk);
                    end
                end
            end
        end
    endtask

    task automatic end_request();
        begin
            @(negedge pclk);
            rq_tvalid = 1'b0; rq_tlast = 1'b0;
        end
    endtask

    task automatic wait_idle();
        integer guard;
        begin
            guard = 0;
            @(negedge pclk);
            while (!ep_idle && guard < 4000) begin @(negedge pclk); guard = guard + 1; end
            if (guard >= 4000) begin $display("FAIL endpoint idle timeout"); fails = fails + 1; end
        end
    endtask

    task automatic pcie_mwr(input logic [31:0] addr, input logic [31:0] data);
        begin
            send_beat({16'h0000, tag, 8'h0F, 32'h4000_0001}, 8'hFF, 1'b0);   // DW1 | DW0 (MWr 3DW, 1 DW)
            send_beat({data, addr[31:2], 2'b00}, 8'hFF, 1'b1);               // DW3 data | DW2 address
            end_request();
            tag = tag + 8'd1;
            wait_idle();
        end
    endtask

    task automatic pcie_mrd(input logic [31:0] addr, output logic [31:0] data);
        logic [63:0] b0, b1;
        integer n, guard;
        logic last;
        begin
            send_beat({16'h0000, tag, 8'h0F, 32'h0000_0001}, 8'hFF, 1'b0);   // MRd 3DW, 1 DW
            send_beat({32'h0, addr[31:2], 2'b00}, 8'h0F, 1'b1);
            end_request();
            n = 0; guard = 0; last = 1'b0; b0 = '0; b1 = '0;
            while (!last && guard < 4000) begin
                if (cpl_tvalid) begin
                    if (n == 0) b0 = cpl_tdata; else b1 = cpl_tdata;
                    last = cpl_tlast;
                    n = n + 1;
                end
                @(negedge pclk);
                guard = guard + 1;
            end
            if (!last) begin $display("FAIL completion timeout"); fails = fails + 1; end
            last_cpl_status = b0[47:45];
            // Validate completion header (CplD or UR Cpl)
            check(b0[63:48] == 16'h0100, "Completer ID == 01:00.0");
            check(b0[28:24] == 5'b01010, "Completion Type == 01010");
            check(b1[31:16] == 16'h0000, "Requester ID echoed");
            check(b1[15:8]  == tag,      "Tag echoed");
            check(b1[6:0]   == addr[6:0], "Lower Address echoed");
            data = (b0[30:29] == 2'b10 && b0[47:45] == 3'b000) ? b1[63:32] : 32'hFFFF_FFFF;
            tag = tag + 8'd1;
            wait_idle();
        end
    endtask

    logic [31:0] rd;
    integer msi_before;

    initial begin
        $display("TB_SC_ARTIX7_PCIE_TOP: SC-200 REV 2.2 PCIe Gen2 x4 Root-Complex TLP suite");
        repeat (20) @(posedge sclk);
        perst_n = 1'b1;
        wait (lnk_cls != 4'd0);
        repeat (20) @(posedge sclk);

        // 1. Link status: Gen2 5.0 GT/s x4 (never Gen3)
        check_eq({28'd0, lnk_cls}, 32'd2, "LnkSta CLS == 2 (5.0 GT/s Gen2)");
        check_eq({26'd0, lnk_nlw}, 32'd4, "LnkSta NLW == x4");
        check(led_link, "PCIe link-up LED");

        // 2. BAR0 identity over MRd/CplD
        pcie_mrd(BAR0 + 32'h000, rd); check_eq(rd, 32'h5343_4F52, "MAGIC via CplD");
        check_eq(last_cpl_status, 0, "CplD status SC");
        pcie_mrd(BAR0 + 32'h004, rd); check_eq(rd, 32'h0001_0000, "FIRMWARE_VERSION via CplD");

        // 3. DNA_PORT (simulation constant 57'h1A2B3C4D5E6F789)
        pcie_mrd(BAR0 + {20'd0, REG_SILICON_DNA_LO}, rd); check_eq(rd, 32'hD5E6_F789, "DNA_LO 0x08C");
        pcie_mrd(BAR0 + {20'd0, REG_SILICON_DNA_HI}, rd); check_eq(rd, 32'h81A2_B3C4, "DNA_HI 0x090 (valid|dna[56:32])");

        // 4. Posted MWr + read-back
        pcie_mwr(BAR0 + {20'd0, REG_MOTION_LIMIT_UM}, 32'd1234);
        pcie_mrd(BAR0 + {20'd0, REG_MOTION_LIMIT_UM}, rd); check_eq(rd, 32'd1234, "MWr/MRd read-back");

        // 5. BAR0 miss -> Unsupported Request completion
        pcie_mrd(32'hE000_0040, rd);
        check_eq(last_cpl_status, 1, "UR completion status");
        check_eq(rd, 32'hFFFF_FFFF, "UR -> all-ones");
        check_eq(ur_count, 32'd1, "UR counter");

        // 6. Arm and dispatch one valid XY2-100 frame on the 20 kHz pacer
        foot_pedal = 1'b1;
        pcie_mwr(BAR0 + {20'd0, REG_WATCHDOG_HEARTBEAT}, 32'd1);
        pcie_mwr(BAR0 + {20'd0, REG_PACER_CYCLES}, 32'd200);
        pcie_mwr(BAR0 + {20'd0, REG_ACTIVE_PHY_MASK}, 32'h8000_003F);         // ParityEn + PHYs 0..5
        pcie_mwr(BAR0 + {20'd0, REG_SYSTEM_CONTROL}, 32'h0000_000B);          // Arm + LaserEn + ParityEn
        pcie_mrd(BAR0 + {20'd0, REG_STATUS_FLAGS}, rd); check(rd[2], "Interlock OK after arm");
        // Valid even-parity frame: phy 0, gate 0, ch_a = 0x0003 (2 ones -> even)
        pcie_mwr(BAR0 + {20'd0, REG_FIFO_PUSH_LO}, 32'h0000_0003);
        pcie_mwr(BAR0 + {20'd0, REG_FIFO_PUSH_HI}, 32'h0000_0000);
        repeat (600) @(posedge sclk);
        check_eq(dispatch_cnt[0], 1, "PHY0 dispatch strobe (frame launched by pacer)");

        // 7. BAR0 ingress parity corruption -> CAUSE_FRAME_PARITY_ERR (9), frame rejected
        pcie_mwr(BAR0 + {20'd0, REG_FIFO_PUSH_LO}, 32'h0000_0001);            // odd parity
        pcie_mwr(BAR0 + {20'd0, REG_FIFO_PUSH_HI}, 32'h0000_0000);
        pcie_mrd(BAR0 + {20'd0, REG_INTERLOCK_CAUSE}, rd); check_eq(rd, 32'd9, "Ingress parity -> CAUSE_FRAME_PARITY_ERR");
        pcie_mrd(BAR0 + {20'd0, REG_FAULT_CLK_DELTA}, rd); check_eq(rd, 32'd1, "FAULT_CLK_DELTA == 1 clk");
        pcie_mrd(BAR0 + {20'd0, REG_FIFO_DEPTH}, rd); check_eq(rd, 32'd0, "Corrupted frame never queued");
        check(!shutter_24v_en && !laser_gate, "Actuation cut on parity trip");
        repeat (40) @(posedge sclk);
        check(msi_count >= 32'd1, "SAF-01 MSI raised");

        // 8. Recover, then E-Stop open -> CAUSE_E_STOP_BUTTON + MSI, reset refused while open
        pcie_mwr(BAR0 + {20'd0, REG_SYSTEM_CONTROL}, 32'h0000_0000);
        pcie_mwr(BAR0 + {20'd0, REG_WATCHDOG_HEARTBEAT}, 32'd2);
        pcie_mwr(BAR0 + {20'd0, REG_SYSTEM_CONTROL}, 32'h0000_0004);
        pcie_mrd(BAR0 + {20'd0, REG_INTERLOCK_CAUSE}, rd); check_eq(rd, 32'd0, "Interlock cleared");
        msi_before = msi_count;
        estop_ok = 1'b0;
        repeat (40) @(posedge sclk);
        pcie_mrd(BAR0 + {20'd0, REG_INTERLOCK_CAUSE}, rd); check_eq(rd, 32'd1, "E-Stop -> CAUSE_E_STOP_BUTTON");
        check(msi_count == msi_before + 1, "E-Stop MSI raised");
        check(led_fault, "SAF-01 fault LED");
        pcie_mwr(BAR0 + {20'd0, REG_SYSTEM_CONTROL}, 32'h0000_0004);
        pcie_mrd(BAR0 + {20'd0, REG_INTERLOCK_CAUSE}, rd); check_eq(rd, 32'd1, "Reset refused while E-Stop open");
        estop_ok = 1'b1;
        pcie_mwr(BAR0 + {20'd0, REG_SYSTEM_CONTROL}, 32'h0000_0004);
        pcie_mrd(BAR0 + {20'd0, REG_INTERLOCK_CAUSE}, rd); check_eq(rd, 32'd0, "Reset accepted after E-Stop closed");

        if (fails == 0) begin
            $display("TB_SC_ARTIX7_PCIE_TOP: ALL %0d CHECKS PASSED", checks);
            $finish;
        end else begin
            $display("TB_SC_ARTIX7_PCIE_TOP: %0d of %0d CHECKS FAILED", fails, checks);
            $fatal(1);
        end
    end

    initial begin
        #5_000_000;
        $display("FAIL global timeout");
        $fatal(1);
    end

endmodule : tb_sc_artix7_pcie_top
