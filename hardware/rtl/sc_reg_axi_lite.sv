// AXI4-Lite BAR0 Register File (0x0000 - 0x004C)
// Implements SurgicalCore FPGARegisters + 64-bit Galvo FIFO push port.

module sc_reg_axi_lite
    import sc_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // AXI4-Lite Slave Interface
    input  logic [11:0] s_axi_awaddr,
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    input  logic [31:0] s_axi_wdata,
    input  logic [3:0]  s_axi_wstrb,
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

    // Control Outputs
    output logic        arm_req_o,
    output logic        laser_en_req_o,
    output logic        reset_interlock_o,
    output logic        watchdog_kick_o,
    output logic        parity_check_en_o,
    output logic        underrun_check_en_o,
    output logic [31:0] motion_disp_sw_o,
    output logic [31:0] motion_limit_um_o,
    output logic [31:0] min_sdf_um_o,
    output logic [31:0] safety_floor_um_o,
    output logic [31:0] pacer_cycles_o,
    output logic [31:0] active_phy_mask_o,

    // FIFO Push & Control
    output logic        fifo_flush_o,
    output logic        fifo_push_valid_o,
    output logic [63:0] fifo_push_data_o,

    // Status & Telemetry Inputs
    input  logic        interlock_ok_i,
    input  logic        laser_active_i,
    input  shutter_state_t   shutter_state_i,
    input  aom_rf_state_t    aom_rf_state_i,
    input  interlock_cause_t latched_cause_i,
    input  logic        estop_closed_ok_i,
    input  logic        fifo_empty_i,
    input  logic        fifo_full_i,
    input  logic [31:0] fifo_head_i,
    input  logic [31:0] fifo_tail_i,
    input  logic [31:0] fifo_depth_i,
    input  logic [31:0] crater_depth_um_i,
    input  logic [31:0] energy_delivered_uj_i,
    input  logic [31:0] vaporized_voxels_i,
    input  logic [31:0] fault_clk_delta_i
);

    logic [31:0] sys_ctrl_reg;
    logic [31:0] watchdog_reg;
    logic [31:0] fifo_lo_reg;

    // Latch write address + data independently
    logic        aw_seen, w_seen;
    logic [11:0] aw_addr_lat;
    logic [31:0] w_data_lat;
    logic        wr_fire;

    assign s_axi_awready = !aw_seen && !s_axi_bvalid;
    assign s_axi_wready  = !w_seen  && !s_axi_bvalid;
    assign s_axi_bresp   = 2'b00; // OKAY
    assign s_axi_rresp   = 2'b00; // OKAY
    assign s_axi_arready = !s_axi_rvalid;

    assign wr_fire = (aw_seen || s_axi_awvalid) && (w_seen || s_axi_wvalid) && !s_axi_bvalid;

    logic [11:0] eff_awaddr;
    logic [31:0] eff_wdata;
    assign eff_awaddr = aw_seen ? aw_addr_lat : s_axi_awaddr;
    assign eff_wdata  = w_seen  ? w_data_lat  : s_axi_wdata;

    assign arm_req_o           = sys_ctrl_reg[0];
    assign laser_en_req_o      = sys_ctrl_reg[1];
    assign parity_check_en_o   = sys_ctrl_reg[3] || active_phy_mask_o[31];
    assign underrun_check_en_o = sys_ctrl_reg[4] || active_phy_mask_o[30];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_seen           <= 1'b0;
            w_seen            <= 1'b0;
            aw_addr_lat       <= 12'd0;
            w_data_lat        <= 32'd0;
            s_axi_bvalid      <= 1'b0;
            s_axi_rvalid      <= 1'b0;
            s_axi_rdata       <= 32'd0;
            sys_ctrl_reg      <= 32'd0;
            watchdog_reg      <= 32'd0;
            motion_disp_sw_o  <= 32'd0;
            motion_limit_um_o <= MAX_MOTION_UM;
            min_sdf_um_o      <= DEFAULT_MIN_SDF_UM;
            safety_floor_um_o <= 32'd0;
            pacer_cycles_o    <= 32'd0;
            active_phy_mask_o <= DEFAULT_ACTIVE_PHY_MASK;
            fifo_lo_reg       <= 32'd0;
            fifo_push_data_o  <= 64'd0;
            fifo_push_valid_o <= 1'b0;
            fifo_flush_o      <= 1'b0;
            reset_interlock_o <= 1'b0;
            watchdog_kick_o   <= 1'b0;
        end else begin
            // Single-cycle pulse outputs
            fifo_push_valid_o <= 1'b0;
            fifo_flush_o      <= 1'b0;
            reset_interlock_o <= 1'b0;
            watchdog_kick_o   <= 1'b0;

            // Write channel handshake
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

                case (eff_awaddr)
                    REG_SYSTEM_CONTROL: begin
                        sys_ctrl_reg[1:0] <= eff_wdata[1:0];
                        sys_ctrl_reg[4:3] <= eff_wdata[4:3];
                        if (eff_wdata[2]) begin
                            reset_interlock_o <= 1'b1;
                        end
                    end
                    REG_WATCHDOG_HEARTBEAT: begin
                        watchdog_reg    <= eff_wdata;
                        watchdog_kick_o <= 1'b1;
                    end
                    REG_MOTION_DISPLACEMENT_UM: begin
                        motion_disp_sw_o <= eff_wdata;
                    end
                    REG_MOTION_LIMIT_UM: begin
                        motion_limit_um_o <= eff_wdata;
                    end
                    REG_MIN_SDF_UM: begin
                        min_sdf_um_o <= eff_wdata;
                    end
                    REG_SAFETY_FLOOR_UM: begin
                        safety_floor_um_o <= eff_wdata;
                    end
                    REG_PACER_CYCLES: begin
                        pacer_cycles_o <= eff_wdata;
                    end
                    REG_ACTIVE_PHY_MASK: begin
                        active_phy_mask_o <= eff_wdata;
                    end
                    REG_FIFO_PUSH_LO: begin
                        fifo_lo_reg <= eff_wdata;
                    end
                    REG_FIFO_PUSH_HI: begin
                        fifo_push_data_o  <= {eff_wdata, fifo_lo_reg};
                        fifo_push_valid_o <= 1'b1;
                    end
                    REG_FIFO_CTRL: begin
                        if (eff_wdata[0]) begin
                            fifo_flush_o <= 1'b1;
                        end
                    end
                    default: ;
                endcase
            end else if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end

            // Read channel handshake
            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_rvalid <= 1'b1;
                case (s_axi_araddr)
                    REG_FPGA_MAGIC_ID:          s_axi_rdata <= MAGIC_ID_VAL;
                    REG_FIRMWARE_VERSION:       s_axi_rdata <= FIRMWARE_VER_VAL;
                    REG_SYSTEM_CONTROL:         s_axi_rdata <= sys_ctrl_reg;
                    REG_STATUS_FLAGS:           s_axi_rdata <= {27'd0, fifo_full_i, fifo_empty_i, interlock_ok_i, laser_active_i, 1'b1};
                    REG_SHUTTER_STATE:          s_axi_rdata <= {30'd0, shutter_state_i};
                    REG_WATCHDOG_HEARTBEAT:     s_axi_rdata <= watchdog_reg;
                    REG_INTERLOCK_CAUSE:        s_axi_rdata <= {28'd0, latched_cause_i};
                    REG_AOM_RF_STATE:           s_axi_rdata <= {30'd0, aom_rf_state_i};
                    REG_GALVO_QUEUE_HEAD:       s_axi_rdata <= fifo_head_i;
                    REG_GALVO_QUEUE_TAIL:       s_axi_rdata <= fifo_tail_i;
                    REG_ESTOP_STATE:            s_axi_rdata <= {31'd0, estop_closed_ok_i};
                    REG_MOTION_DISPLACEMENT_UM: s_axi_rdata <= motion_disp_sw_o;
                    REG_CRATER_DEPTH_UM:        s_axi_rdata <= crater_depth_um_i;
                    REG_ENERGY_DELIVERED_UJ:    s_axi_rdata <= energy_delivered_uj_i;
                    REG_VAPORIZED_VOXELS:       s_axi_rdata <= vaporized_voxels_i;
                    REG_MOTION_LIMIT_UM:        s_axi_rdata <= motion_limit_um_o;
                    REG_FIFO_DEPTH:             s_axi_rdata <= fifo_depth_i;
                    REG_MIN_SDF_UM:             s_axi_rdata <= min_sdf_um_o;
                    REG_SAFETY_FLOOR_UM:        s_axi_rdata <= safety_floor_um_o;
                    REG_PACER_CYCLES:           s_axi_rdata <= pacer_cycles_o;
                    REG_ACTIVE_PHY_MASK:        s_axi_rdata <= active_phy_mask_o;
                    REG_FAULT_CLK_DELTA:        s_axi_rdata <= fault_clk_delta_i;
                    default:                    s_axi_rdata <= 32'hFFFF_FFFF;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end

endmodule : sc_reg_axi_lite
