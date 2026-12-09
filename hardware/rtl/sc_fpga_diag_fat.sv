// Stage-8A Factory Acceptance Test (FAT) diagnostic bitstream top.
//
// Purpose: bring-up / production-line verification of a bare SC FPGA carrier
// board. Contains ZERO clinical DSP, galvo trajectory demux or SDF ablation
// logic. It only exercises:
//   * AXI4-Lite BAR0 register access (same port names/widths as sc_fpga_top)
//   * Silicon DNA readout (sc_dna_port_reader from sc_pkg.sv)
//   * CRC-32 (IEEE 802.3, reflected, poly 0xEDB88320, zlib-compatible) frame
//     integrity engine + completed-frame counter
//   * Deterministic 20.000 kHz pacer (PACER_CYCLES_P clk cycles per tick)
//   * 6-group PHY loopback (LFSR pattern on phy_lb_tx_o, compared on phy_lb_rx_i)
//   * SAF-01 fault latch: E-Stop loop, shutter-stuck sensor, generic fault pin
//     -> all actuation enables cut at the first clock edge after the fault
//        is registered (pin -> outputs low in 2 clk edges = 20 ns << 2 us).
//
// BAR0 map (32-bit word access, wstrb ignored -- full-word writes only):
//   0x000 RO  MAGIC            0x53434F52 ("SCOR")
//   0x004 RO  DIAG_VERSION     0x8A010000 (Stage 8A, rev 1)
//   0x008 RW  SYSTEM_CONTROL   [0] arm (RW; auto-cleared when SAF-01 latches)
//                              [2] reset SAF-01 latch (WO pulse; honoured only
//                                  when all fault pins are healthy)
//   0x00C RO  STATUS           [0] arm [1] shutter_24v_en_o [2] interlock_ok
//                              [3] fault_now [4] estop_ok(sync) [5] shutter_closed(sync)
//                              [6] fault_inject(sync) [7] dna_valid [8] crc_done
//                              [9] saf01_fault_latched
//   0x010 W1C SHUTTER_LATCH    [0] shutter fault latched (sensor open while
//                                  shutter_24v_en_o==0 for > SHUTTER_GRACE_P cycles);
//                                  W1C has no effect while the fault persists
//   0x018 RO  INTERLOCK_CAUSE  [3:0] first cause: 0 none, 1 E-Stop, 7 shutter stuck,
//                                  15 generic fault_inject_i
//   0x028 W1C ESTOP_LATCH      [0] E-Stop latched (estop_closed_ok_i==0);
//                                  W1C has no effect while the pin is still 0
//   0x084 RW  ACTIVE_PHY_MASK  [5:0] enabled loopback / actuation groups (reset 0x3F)
//                                  (write restarts loopback test & clears mismatches)
//   0x088 RO  FAULT_CLK_DELTA  clk edges from registered fault detection to the
//                              edge at which ALL actuation outputs were observed low
//                              (1 when armed; 0 if nothing was enabled at fault time)
//   0x08C RO  DNA_LO           dna[31:0]
//   0x090 RO  DNA_HI           {dna_valid, 6'b0, dna[56:32]}
//   0x094 RW  CRC_CTRL         W: [0] start (seed 0xFFFFFFFF, clear count/done),
//                                 [31:16] expected word count (latched on every write)
//                              R: [15:0] words pushed, [16] done, [31:17] 0
//   0x098 WO  CRC_PUSH         feed one 32-bit word, LE byte order (byte0 = data[7:0])
//   0x09C RO  CRC_RESULT       ~crc (final XOR 0xFFFFFFFF applied) == zlib.crc32()
//   0x0A0 RO  CRC_FRAME_COUNT  frames completed (pushed words reached expected count)
//   0x0A4 RO/W1C LB_STATUS     [5:0] per-group PASS, [13:8] per-group mismatch
//                              sticky (W1C, also restarts the sample counter),
//                              [31:16] compare-sample count (saturating)
//   0x0A8 RO  PACER_TICKS      number of pacer ticks since reset
//   0x0AC RO  PACER_PERIOD     PACER_CYCLES_P (5000 => 20.000 kHz @ 100 MHz)
//   other     RO  0xDEADBEEF   (unmapped address marker for decode diagnostics)
// AXI responses are always OKAY.

module sc_fpga_diag_fat
    import sc_pkg::*;
#(
    parameter int unsigned PACER_CYCLES_P    = PACER_CYCLES,        // 5000 @ 100 MHz
    parameter int unsigned SHUTTER_GRACE_P   = SHUTTER_MAX_CYCLES,  // 6 ms transit grace
    parameter int unsigned LB_MIN_SAMPLES_P  = 256                  // compares before PASS
) (
    input  logic        clk,
    input  logic        rst_n,

    // AXI4-Lite BAR0 slave (identical to sc_fpga_top)
    input  logic [11:0] s_axi_awaddr,
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    input  logic [31:0] s_axi_wdata,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [3:0]  s_axi_wstrb,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,
    output logic [1:0]  s_axi_bresp,
    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,
    input  logic [11:0] s_axi_araddr,
    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,
    output logic [31:0] s_axi_rdata,
    output logic [1:0]  s_axi_rresp,
    output logic        s_axi_rvalid,
    input  logic        s_axi_rready,

    // Fault pins
    input  logic        estop_closed_ok_i,      // 24 V E-Stop loop, 1 = OK
    input  logic        shutter_closed_sensor_i, // 1 = shutter closed
    input  logic        fault_inject_i,          // generic SAF-01 fault pin, 1 = fault

    // PHY loopback groups
    output logic [5:0]  phy_lb_tx_o,
    input  logic [5:0]  phy_lb_rx_i,

    // Actuation enables
    output logic [5:0]  actuation_en_o,
    output logic        shutter_24v_en_o,

    output logic        pacer_tick_o,
    output logic        saf01_fault_latched_o
);

    // ------------------------------------------------------------------
    // Local register offsets (DFAT_ prefix avoids clashes with sc_pkg)
    // ------------------------------------------------------------------
    localparam logic [11:0] DFAT_REG_CRC_CTRL     = 12'h094;
    localparam logic [11:0] DFAT_REG_CRC_PUSH     = 12'h098;
    localparam logic [11:0] DFAT_REG_CRC_RESULT   = 12'h09C;
    localparam logic [11:0] DFAT_REG_FRAME_CNT    = 12'h0A0;
    localparam logic [11:0] DFAT_REG_LB_STATUS    = 12'h0A4;
    localparam logic [11:0] DFAT_REG_PACER_TICKS  = 12'h0A8;
    localparam logic [11:0] DFAT_REG_PACER_PERIOD = 12'h0AC;

    localparam logic [31:0] DFAT_DIAG_VERSION     = 32'h8A01_0000;
    localparam logic [31:0] DFAT_UNMAPPED         = 32'hDEAD_BEEF;
    localparam logic [31:0] DFAT_CRC_POLY         = 32'hEDB8_8320;
    localparam logic [3:0]  DFAT_CAUSE_INJECT     = 4'hF;

    // IEEE 802.3 reflected CRC-32 update over one 32-bit LE word
    // (bit 0 of byte 0 first == data[0] first).
    function automatic logic [31:0] crc32_word(input logic [31:0] c_in, input logic [31:0] d);
        logic [31:0] c;
        c = c_in;
        for (int i = 0; i < 32; i++) begin
            c = (c[0] ^ d[i]) ? ((c >> 1) ^ DFAT_CRC_POLY) : (c >> 1);
        end
        return c;
    endfunction

    // ------------------------------------------------------------------
    // Silicon DNA
    // ------------------------------------------------------------------
    logic [56:0] dna_val;
    logic        dna_valid;

    sc_dna_port_reader u_dna (
        .clk         (clk),
        .rst_n       (rst_n),
        .dna_val_o   (dna_val),
        .dna_valid_o (dna_valid)
    );

    // ------------------------------------------------------------------
    // Fault pin synchronisers (first stage feeds the cut-off decision so the
    // pin -> outputs-low latency is 2 clk edges)
    // ------------------------------------------------------------------
    logic estop_s1, shut_s1, inj_s1;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            estop_s1 <= 1'b1;
            shut_s1  <= 1'b1;
            inj_s1   <= 1'b0;
        end else begin
            estop_s1 <= estop_closed_ok_i;
            shut_s1  <= shutter_closed_sensor_i;
            inj_s1   <= fault_inject_i;
        end
    end

    // Shutter stuck-open detection: sensor reports open while the 24 V
    // solenoid is de-energised for longer than the mechanical transit grace.
    logic [31:0] shut_grace_cnt;
    logic        shutter_trip;
    assign shutter_trip = (shut_grace_cnt >= SHUTTER_GRACE_P);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            shut_grace_cnt <= 32'd0;
        end else if (!shut_s1 && !shutter_24v_en_o) begin
            if (!shutter_trip) shut_grace_cnt <= shut_grace_cnt + 32'd1;
        end else begin
            shut_grace_cnt <= 32'd0;
        end
    end

    logic estop_fault, inject_fault, fault_now;
    assign estop_fault  = !estop_s1;
    assign inject_fault = inj_s1;
    assign fault_now    = estop_fault || inject_fault || shutter_trip;

    // ------------------------------------------------------------------
    // AXI4-Lite handshake (same style as sc_reg_axi_lite)
    // ------------------------------------------------------------------
    logic        aw_seen, w_seen;
    logic [11:0] aw_addr_lat;
    logic [31:0] w_data_lat;
    logic        wr_fire;
    logic [11:0] eff_awaddr;
    logic [31:0] eff_wdata;

    assign s_axi_awready = !aw_seen && !s_axi_bvalid;
    assign s_axi_wready  = !w_seen  && !s_axi_bvalid;
    assign s_axi_bresp   = 2'b00;
    assign s_axi_rresp   = 2'b00;
    assign s_axi_arready = !s_axi_rvalid;
    assign wr_fire    = (aw_seen || s_axi_awvalid) && (w_seen || s_axi_wvalid) && !s_axi_bvalid;
    assign eff_awaddr = aw_seen ? aw_addr_lat : s_axi_awaddr;
    assign eff_wdata  = w_seen  ? w_data_lat  : s_axi_wdata;

    // Write strobes decoded for the functional blocks
    logic wr_sysctl, wr_shut_w1c, wr_estop_w1c, wr_phy_mask, wr_crc_ctrl, wr_crc_push, wr_lb_w1c;
    assign wr_sysctl    = wr_fire && (eff_awaddr == REG_SYSTEM_CONTROL);
    assign wr_shut_w1c  = wr_fire && (eff_awaddr == REG_SHUTTER_STATE)   && eff_wdata[0];
    assign wr_estop_w1c = wr_fire && (eff_awaddr == REG_ESTOP_STATE)     && eff_wdata[0];
    assign wr_phy_mask  = wr_fire && (eff_awaddr == REG_ACTIVE_PHY_MASK);
    assign wr_crc_ctrl  = wr_fire && (eff_awaddr == DFAT_REG_CRC_CTRL);
    assign wr_crc_push  = wr_fire && (eff_awaddr == DFAT_REG_CRC_PUSH);
    assign wr_lb_w1c    = wr_fire && (eff_awaddr == DFAT_REG_LB_STATUS) && (|eff_wdata[13:8]);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_seen      <= 1'b0;
            w_seen       <= 1'b0;
            aw_addr_lat  <= 12'd0;
            w_data_lat   <= 32'd0;
            s_axi_bvalid <= 1'b0;
        end else begin
            if (s_axi_awvalid && s_axi_awready) begin
                aw_seen     <= 1'b1;
                aw_addr_lat <= s_axi_awaddr;
            end
            if (s_axi_wvalid && s_axi_wready) begin
                w_seen     <= 1'b1;
                w_data_lat <= s_axi_wdata;
            end
            if (wr_fire) begin
                aw_seen      <= 1'b0;
                w_seen       <= 1'b0;
                s_axi_bvalid <= 1'b1;
            end else if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // SAF-01 latch, arm and actuation enables
    // ------------------------------------------------------------------
    logic        arm_reg;
    logic        saf_latched;
    logic [3:0]  cause_reg;
    logic [5:0]  phy_mask;
    logic        en_next;
    logic        any_en;
    logic        meas_locked;
    logic [31:0] meas_cnt;
    logic [31:0] fault_clk_delta;
    logic        shut_latch, estop_latch;

    assign en_next = arm_reg && !saf_latched && !fault_now;
    assign any_en  = (|actuation_en_o) || shutter_24v_en_o;
    assign saf01_fault_latched_o = saf_latched;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            arm_reg          <= 1'b0;
            saf_latched      <= 1'b0;
            cause_reg        <= CAUSE_NONE;
            actuation_en_o   <= 6'd0;
            shutter_24v_en_o <= 1'b0;
            meas_locked      <= 1'b0;
            meas_cnt         <= 32'd0;
            fault_clk_delta  <= 32'd0;
            shut_latch       <= 1'b0;
            estop_latch      <= 1'b0;
        end else begin
            // Registered outputs: cut at the first edge where fault_now is seen.
            actuation_en_o   <= en_next ? phy_mask : 6'd0;
            shutter_24v_en_o <= en_next;

            // Arm bit (host RW), cleared by any fault
            if (wr_sysctl) arm_reg <= eff_wdata[0];
            if (fault_now) arm_reg <= 1'b0;

            // SAF-01 latch
            if (fault_now) begin
                saf_latched <= 1'b1;
                if (!saf_latched && cause_reg == CAUSE_NONE) begin
                    if (estop_fault)       cause_reg <= CAUSE_E_STOP_BUTTON;
                    else if (shutter_trip) cause_reg <= CAUSE_SHUTTER_STUCK_OPEN;
                    else                   cause_reg <= DFAT_CAUSE_INJECT;
                end
            end else if (wr_sysctl && eff_wdata[2]) begin
                saf_latched <= 1'b0;
                cause_reg   <= CAUSE_NONE;
            end

            // FAULT_CLK_DELTA: count edges from registered detection until all
            // actuation outputs are observed low (first fault after each reset).
            if (wr_sysctl && eff_wdata[2] && !fault_now) begin
                meas_locked <= 1'b0;
                meas_cnt    <= 32'd0;
            end else if (!meas_locked && (fault_now || meas_cnt != 32'd0)) begin
                if (!any_en) begin
                    meas_locked     <= 1'b1;
                    fault_clk_delta <= meas_cnt;
                end else begin
                    meas_cnt <= meas_cnt + 32'd1;
                end
            end

            // Sticky W1C latches (set has priority while the fault persists)
            if (shutter_trip)     shut_latch <= 1'b1;
            else if (wr_shut_w1c) shut_latch <= 1'b0;

            if (estop_fault)       estop_latch <= 1'b1;
            else if (wr_estop_w1c) estop_latch <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // CRC-32 frame engine
    // ------------------------------------------------------------------
    logic [31:0] crc_reg;
    logic [15:0] crc_words;
    logic [15:0] crc_expected;
    logic        crc_done;
    logic [31:0] frame_cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            crc_reg      <= 32'hFFFF_FFFF;
            crc_words    <= 16'd0;
            crc_expected <= 16'd0;
            crc_done     <= 1'b0;
            frame_cnt    <= 32'd0;
        end else if (wr_crc_ctrl) begin
            crc_expected <= eff_wdata[31:16];
            if (eff_wdata[0]) begin
                crc_reg   <= 32'hFFFF_FFFF;
                crc_words <= 16'd0;
                crc_done  <= 1'b0;
            end
        end else if (wr_crc_push) begin
            crc_reg   <= crc32_word(crc_reg, eff_wdata);
            crc_words <= crc_words + 16'd1;
            if (!crc_done && (crc_words + 16'd1) == crc_expected) begin
                crc_done  <= 1'b1;
                frame_cnt <= frame_cnt + 32'd1;
            end
        end
    end

    // ------------------------------------------------------------------
    // 20 kHz pacer
    // ------------------------------------------------------------------
    logic [31:0] pacer_cnt;
    logic [31:0] pacer_ticks;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pacer_cnt    <= 32'd0;
            pacer_ticks  <= 32'd0;
            pacer_tick_o <= 1'b0;
        end else if (pacer_cnt == PACER_CYCLES_P - 1) begin
            pacer_cnt    <= 32'd0;
            pacer_ticks  <= pacer_ticks + 32'd1;
            pacer_tick_o <= 1'b1;
        end else begin
            pacer_cnt    <= pacer_cnt + 32'd1;
            pacer_tick_o <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // PHY loopback
    // ------------------------------------------------------------------
    logic [15:0] lfsr;
    logic [5:0]  tx_d1, tx_d2, rx_s1, rx_s2;
    logic [5:0]  lb_mismatch;
    logic [15:0] lb_samples;
    logic [2:0]  lb_settle;
    logic [5:0]  lb_pass;

    assign lb_pass = phy_mask & ~lb_mismatch & {6{lb_samples >= LB_MIN_SAMPLES_P[15:0]}};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lfsr        <= 16'hACE1;
            phy_lb_tx_o <= 6'd0;
            tx_d1       <= 6'd0;
            tx_d2       <= 6'd0;
            rx_s1       <= 6'd0;
            rx_s2       <= 6'd0;
            lb_mismatch <= 6'd0;
            lb_samples  <= 16'd0;
            lb_settle   <= 3'd4;
            phy_mask    <= DEFAULT_ACTIVE_PHY_MASK[5:0];
        end else begin
            // Galois LFSR x^16 + x^14 + x^13 + x^11 + 1
            lfsr        <= lfsr[0] ? ((lfsr >> 1) ^ 16'hB400) : (lfsr >> 1);
            phy_lb_tx_o <= {lfsr[15], lfsr[12], lfsr[9], lfsr[6], lfsr[3], lfsr[0]} & phy_mask;
            tx_d1       <= phy_lb_tx_o;
            tx_d2       <= tx_d1;
            rx_s1       <= phy_lb_rx_i;
            rx_s2       <= rx_s1;

            if (wr_phy_mask) begin
                phy_mask    <= eff_wdata[5:0];
                lb_mismatch <= 6'd0;
                lb_samples  <= 16'd0;
                lb_settle   <= 3'd4;
            end else if (wr_lb_w1c) begin
                lb_mismatch <= lb_mismatch & ~eff_wdata[13:8];
                lb_samples  <= 16'd0;
                lb_settle   <= 3'd4;
            end else if (lb_settle != 3'd0) begin
                lb_settle <= lb_settle - 3'd1;
            end else begin
                lb_mismatch <= lb_mismatch | ((rx_s2 ^ tx_d2) & phy_mask);
                if (lb_samples != 16'hFFFF) lb_samples <= lb_samples + 16'd1;
            end
        end
    end

    // ------------------------------------------------------------------
    // Read channel
    // ------------------------------------------------------------------
    logic [31:0] rd_mux;
    logic [31:0] dna_lo_w, dna_hi_w;
    assign dna_lo_w = dna_val[31:0];
    assign dna_hi_w = {dna_valid, 6'd0, dna_val[56:32]};
    always_comb begin
        case (s_axi_araddr)
            REG_FPGA_MAGIC_ID:     rd_mux = MAGIC_ID_VAL;
            REG_FIRMWARE_VERSION:  rd_mux = DFAT_DIAG_VERSION;
            REG_SYSTEM_CONTROL:    rd_mux = {31'd0, arm_reg};
            REG_STATUS_FLAGS:      rd_mux = {22'd0, saf_latched, crc_done, dna_valid, inj_s1,
                                             shut_s1, estop_s1, fault_now, !saf_latched,
                                             shutter_24v_en_o, arm_reg};
            REG_SHUTTER_STATE:     rd_mux = {31'd0, shut_latch};
            REG_INTERLOCK_CAUSE:   rd_mux = {28'd0, cause_reg};
            REG_ESTOP_STATE:       rd_mux = {31'd0, estop_latch};
            REG_ACTIVE_PHY_MASK:   rd_mux = {26'd0, phy_mask};
            REG_FAULT_CLK_DELTA:   rd_mux = fault_clk_delta;
            REG_SILICON_DNA_LO:    rd_mux = dna_lo_w;
            REG_SILICON_DNA_HI:    rd_mux = dna_hi_w;
            DFAT_REG_CRC_CTRL:     rd_mux = {15'd0, crc_done, crc_words};
            DFAT_REG_CRC_RESULT:   rd_mux = ~crc_reg;
            DFAT_REG_FRAME_CNT:    rd_mux = frame_cnt;
            DFAT_REG_LB_STATUS:    rd_mux = {lb_samples, 2'd0, lb_mismatch, 2'd0, lb_pass};
            DFAT_REG_PACER_TICKS:  rd_mux = pacer_ticks;
            DFAT_REG_PACER_PERIOD: rd_mux = PACER_CYCLES_P;
            default:               rd_mux = DFAT_UNMAPPED;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'd0;
        end else if (s_axi_arvalid && s_axi_arready) begin
            s_axi_rvalid <= 1'b1;
            s_axi_rdata  <= rd_mux;
        end else if (s_axi_rvalid && s_axi_rready) begin
            s_axi_rvalid <= 1'b0;
        end
    end

endmodule : sc_fpga_diag_fat
