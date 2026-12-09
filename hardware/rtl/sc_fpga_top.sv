// SurgicalCore FPGA Top-Level (Vivado Synthesis + Verilator C++ Harness)
// Integrates BAR0 AXI4-Lite registers, 64-bit Galvo FIFO, 20 kHz pacer,
// 2 MHz XY2-100 PHY (GLV-01), and SAF-01 hardware safety interlock.

module sc_fpga_top
    import sc_pkg::*;
#(
    parameter int unsigned PACER_CYCLES_P        = PACER_CYCLES,
    parameter int unsigned XY2_HALF_BIT_P        = XY2_HALF_BIT_CYCLES,
    parameter int unsigned WATCHDOG_CYCLES_P     = WATCHDOG_CYCLES,
    parameter int unsigned SHUTTER_MAX_CYCLES_P  = SHUTTER_MAX_CYCLES,
    parameter int unsigned HIFU_HALF_BIT_P       = 2,
    parameter int unsigned CANFD_BIT_CYCLES_P    = 2,
    parameter int unsigned PIEZO_SPI_HALF_BIT_P  = 1,
    parameter logic [15:0] FLUIDICS_PWM_MAX_P    = 16'hFFFF
) (
    input  logic        clk,
    input  logic        rst_n,

    // AXI4-Lite BAR0 Slave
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

    // Physical Safety Inputs
    input  logic        estop_closed_ok_i,
    input  logic        brake_locked_ok_i,
    input  logic        fiber_ok_i,
    input  logic        foot_pedal_i,
    input  logic        shutter_closed_sensor_i,

    // XY2-100 Differential PHY Pins (GLV-01)
    output logic        xy2_sendclk_o,
    output logic        xy2_sync_o,
    output logic        xy2_chx_o,
    output logic        xy2_chy_o,
    input  logic        xy2_status_rx_i,

    // 1030 nm Laser, 635 nm Aiming Reticle & 24V Shutter Actuators (SAF-01 / PHY 0)
    output logic        laser_gate_o,
    output logic [15:0] laser_power_dac_o,
    output logic        shutter_24v_en_o,
    output logic        aiming_beam_en_o,

    // Multi-Modal Physiological Sync Input (default 1'b1 for legacy testbenches)
    input  logic        ecg_rwave_ok_i = 1'b1,

    // PHY 1: Phased-Array HIFU SPI + RF Gate + Crowbar
    output logic        hifu_spi_cs_n_o,
    output logic        hifu_spi_sclk_o,
    output logic        hifu_spi_mosi_o,
    output logic        hifu_rf_gate_o,
    output logic        hifu_crowbar_n_o,

    // PHY 2: Robotic Servo CAN-FD + 24V Fail-Safe Brake
    output logic        canfd_tx_o,
    output logic        robot_brake_release_24v_o,
    output logic [47:0] servo_velocity_cmd_o,

    // PHY 3: 3-Axis Piezo Micro-Stage DACs (Parallel + 24-bit SPI DAC)
    output logic        piezo_gate_o,
    output logic [15:0] piezo_dac_a_o,
    output logic [15:0] piezo_dac_b_o,
    output logic [15:0] piezo_dac_c_o,
    output logic        piezo_dac_sclk_o,
    output logic        piezo_dac_sync_n_o,
    output logic        piezo_dac_sdin_o,

    // PHY 4: Cardiac ECG-Gated IRE High-Voltage Pulser
    output logic        ire_hv_pulse_o,
    output logic [15:0] ire_electrode_mask_o,
    output logic [15:0] ire_hv_dac_o,

    // PHY 5: Fluidics Irrigation/Suction PWMs (Parallel Duty + 1-bit Physical PWM Pins)
    output logic        fluidics_gate_o,
    output logic [15:0] fluidics_pwm_a_o,
    output logic [15:0] fluidics_pwm_b_o,
    output logic [15:0] fluidics_pwm_c_o,
    output logic        fluidics_pwm_pin_a_o,
    output logic        fluidics_pwm_pin_b_o,
    output logic        fluidics_pwm_pin_c_o,

    // Interrupt / Fault Status Output (for PCIe MSI Bridge)
    output logic        saf01_fault_latched_o,

    // Per-PHY frame dispatch strobes: 1-cycle pulse when a FIFO frame is launched into PHY[i].
    // Routed to the carrier debug header / ILA and to the Verilator host harness dispatch counters.
    output logic [5:0]  phy_dispatch_strobe_o
);

    logic             arm_req;
    logic             laser_en_req;
    logic             reset_interlock;
    logic             watchdog_kick;
    logic             parity_check_en;
    logic             underrun_check_en;
    logic [31:0]      motion_disp_sw;
    logic [31:0]      motion_limit_um;
    logic [31:0]      min_sdf_um;
    logic [31:0]      safety_floor_um;
    logic [31:0]      pacer_cycles_cfg;
    logic [31:0]      active_phy_mask;

    logic             fifo_flush;
    logic             fifo_push_valid;
    logic [63:0]      fifo_push_data;
    logic             fifo_push_ready;
    logic             fifo_pop_ready;
    logic             fifo_pop_valid;
    logic [63:0]      fifo_pop_data;
    logic             fifo_empty;
    logic             fifo_full;
    logic [31:0]      fifo_head;
    logic [31:0]      fifo_tail;
    logic [31:0]      fifo_depth;

    logic             pacer_attempt;
    logic             pacer_idle_tick;
    logic             fifo_underrun_err;
    logic             frame_parity_err;
    logic             ire_pulse_attempt;
    logic             ecg_window_err;

    logic             interlock_ok;
    shutter_state_t   shutter_state;
    aom_rf_state_t    aom_rf_state;
    interlock_cause_t latched_cause;
    logic             laser_gate_allow;
    logic [31:0]      fault_clk_delta;
    logic             any_actuation_active;

    logic             xy2_start;
    logic [2:0]       xy2_ctrl;
    logic [15:0]      xy2_x;
    logic [15:0]      xy2_y;
    logic             xy2_busy;
    logic             galvo_err;

    logic             pacer_unused_xy2_start;
    logic [2:0]       pacer_unused_xy2_ctrl;
    logic [15:0]      pacer_unused_xy2_x;
    logic [15:0]      pacer_unused_xy2_y;
    logic             pacer_unused_laser_gate;
    logic [15:0]      pacer_unused_power_dac;

    logic             hifu_start;
    logic             hifu_gate;
    logic [15:0]      hifu_ch_a;
    logic [15:0]      hifu_ch_b;
    logic [15:0]      hifu_ch_c;
    logic             hifu_busy;

    logic             canfd_start;
    logic             canfd_gate;
    logic [2:0]       canfd_submode;
    logic [15:0]      canfd_ch_a;
    logic [15:0]      canfd_ch_b;
    logic [15:0]      canfd_ch_c;
    logic             canfd_busy;

    logic             ire_start;
    logic             ire_gate;
    logic [15:0]      ire_ch_a;
    logic [15:0]      ire_ch_b;
    logic [15:0]      ire_ch_c;

    logic [31:0]      energy_delivered_uj;
    logic [31:0]      vaporized_voxels;
    logic [56:0]      silicon_dna;
    logic             silicon_dna_valid;

    assign any_actuation_active  = laser_gate_o || hifu_rf_gate_o || ire_hv_pulse_o ||
                                   piezo_gate_o || fluidics_gate_o;
    assign saf01_fault_latched_o = !interlock_ok;

    // -------------------------------------------------------------------------
    // BAR0 ingress safety gating (defense-in-depth ahead of the pop-side checks)
    //   - Even-parity verification on the 64-bit BAR0 FIFO commit (REG_FIFO_PUSH_HI):
    //     a corrupted word never enters the real-time FIFO and trips SAF-01 in 1 clk.
    //   - FIFO commits are rejected while SAF-01 is not OK (no post-trip frames).
    //   - The FIFO is flushed while SAF-01 is tripped so no stale actuation frame can
    //     survive a fault and fire after the interlock is re-armed.
    // -------------------------------------------------------------------------
    logic ingress_parity_err;
    logic fifo_push_gated;
    logic fifo_flush_eff;
    logic saf_frame_parity_err;

    assign ingress_parity_err   = fifo_push_valid && parity_check_en && ((^fifo_push_data) != 1'b0);
    assign fifo_push_gated      = fifo_push_valid && interlock_ok && !ingress_parity_err;
    assign fifo_flush_eff       = fifo_flush || !interlock_ok;
    assign saf_frame_parity_err = frame_parity_err || ingress_parity_err;

    // Per-PHY dispatch strobes (mirrors sc_actuator_demux launch qualification)
    for (genvar gi = 0; gi < 6; gi++) begin : g_dispatch_strobe
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                phy_dispatch_strobe_o[gi] <= 1'b0;
            end else begin
                phy_dispatch_strobe_o[gi] <= fifo_pop_ready && !frame_parity_err && interlock_ok && arm_req &&
                                             active_phy_mask[gi] && (fifo_pop_data[56:53] == gi[3:0]);
            end
        end
    end

    sc_reg_axi_lite u_reg_axi (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .s_axi_awaddr          (s_axi_awaddr),
        .s_axi_awvalid         (s_axi_awvalid),
        .s_axi_awready         (s_axi_awready),
        .s_axi_wdata           (s_axi_wdata),
        .s_axi_wstrb           (s_axi_wstrb),
        .s_axi_wvalid          (s_axi_wvalid),
        .s_axi_wready          (s_axi_wready),
        .s_axi_bresp           (s_axi_bresp),
        .s_axi_bvalid          (s_axi_bvalid),
        .s_axi_bready          (s_axi_bready),
        .s_axi_araddr          (s_axi_araddr),
        .s_axi_arvalid         (s_axi_arvalid),
        .s_axi_arready         (s_axi_arready),
        .s_axi_rdata           (s_axi_rdata),
        .s_axi_rresp           (s_axi_rresp),
        .s_axi_rvalid          (s_axi_rvalid),
        .s_axi_rready          (s_axi_rready),
        .arm_req_o             (arm_req),
        .laser_en_req_o        (laser_en_req),
        .reset_interlock_o     (reset_interlock),
        .watchdog_kick_o       (watchdog_kick),
        .parity_check_en_o     (parity_check_en),
        .underrun_check_en_o   (underrun_check_en),
        .motion_disp_sw_o      (motion_disp_sw),
        .motion_limit_um_o     (motion_limit_um),
        .min_sdf_um_o          (min_sdf_um),
        .safety_floor_um_o     (safety_floor_um),
        .pacer_cycles_o        (pacer_cycles_cfg),
        .active_phy_mask_o     (active_phy_mask),
        .aiming_beam_en_o      (aiming_beam_en_o),
        .fifo_flush_o          (fifo_flush),
        .fifo_push_valid_o     (fifo_push_valid),
        .fifo_push_data_o      (fifo_push_data),
        .interlock_ok_i        (interlock_ok),
        .laser_active_i        (any_actuation_active),
        .shutter_state_i       (shutter_state),
        .aom_rf_state_i        (aom_rf_state),
        .latched_cause_i       (latched_cause),
        .estop_closed_ok_i     (estop_closed_ok_i),
        .fifo_empty_i          (fifo_empty),
        .fifo_full_i           (fifo_full),
        .fifo_head_i           (fifo_head),
        .fifo_tail_i           (fifo_tail),
        .fifo_depth_i          (fifo_depth),
        .crater_depth_um_i     (32'd0),
        .energy_delivered_uj_i (energy_delivered_uj),
        .vaporized_voxels_i    (vaporized_voxels),
        .fault_clk_delta_i     (fault_clk_delta),
        .silicon_dna_i         (silicon_dna),
        .silicon_dna_valid_i   (silicon_dna_valid)
    );

    // SC-200 REV 2.2: 57-bit Xilinx 7-Series DNA_PORT readout (sim constant under VERILATOR/SIMULATION)
    sc_dna_port_reader u_dna_port_reader (
        .clk         (clk),
        .rst_n       (rst_n),
        .dna_val_o   (silicon_dna),
        .dna_valid_o (silicon_dna_valid)
    );

    sc_galvo_fifo #(
        .DEPTH  (1024),
        .DATA_W (64)
    ) u_fifo (
        .clk          (clk),
        .rst_n        (rst_n),
        .flush_i      (fifo_flush_eff),
        .push_valid_i (fifo_push_gated),
        .push_data_i  (fifo_push_data),
        .push_ready_o (fifo_push_ready),
        .pop_ready_i  (fifo_pop_ready),
        .pop_valid_o  (fifo_pop_valid),
        .pop_data_o   (fifo_pop_data),
        .empty_o      (fifo_empty),
        .full_o       (fifo_full),
        .head_count_o (fifo_head),
        .tail_count_o (fifo_tail),
        .depth_o      (fifo_depth)
    );

    sc_pacer_20khz #(
        .CYCLES_PER_FRAME (PACER_CYCLES_P)
    ) u_pacer (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .arm_req_i             (arm_req),
        .interlock_ok_i        (interlock_ok),
        .laser_gate_allow_i    (laser_gate_allow),
        .pacer_cycles_i        (pacer_cycles_cfg),
        .underrun_check_en_i   (underrun_check_en),
        .parity_err_suppress_i (frame_parity_err),
        .fifo_valid_i          (fifo_pop_valid),
        .fifo_frame_i          (galvo_frame_t'(fifo_pop_data)),
        .fifo_pop_o            (fifo_pop_ready),
        .pacer_attempt_o       (pacer_attempt),
        .pacer_idle_tick_o     (pacer_idle_tick),
        .fifo_underrun_err_o   (fifo_underrun_err),
        .xy2_start_o           (pacer_unused_xy2_start),
        .xy2_ctrl_o            (pacer_unused_xy2_ctrl),
        .xy2_x_o               (pacer_unused_xy2_x),
        .xy2_y_o               (pacer_unused_xy2_y),
        .laser_gate_o          (pacer_unused_laser_gate),
        .power_dac_o           (pacer_unused_power_dac),
        .energy_delivered_uj_o (energy_delivered_uj),
        .vaporized_voxels_o    (vaporized_voxels)
    );

    sc_actuator_demux #(
        .PIEZO_SPI_HALF_BIT_P (PIEZO_SPI_HALF_BIT_P),
        .FLUIDICS_PWM_MAX_P   (FLUIDICS_PWM_MAX_P)
    ) u_demux (
        .clk                  (clk),
        .rst_n                (rst_n),
        .arm_req_i            (arm_req),
        .interlock_ok_i       (interlock_ok),
        .actuation_allow_i    (laser_gate_allow),
        .parity_check_en_i    (parity_check_en),
        .active_phy_mask_i    (active_phy_mask),
        .pacer_attempt_i      (pacer_attempt),
        .fifo_pop_i           (fifo_pop_ready),
        .fifo_data_i          (fifo_pop_data),
        .pacer_idle_tick_i    (pacer_idle_tick),
        .frame_parity_err_o   (frame_parity_err),
        .ire_pulse_attempt_o  (ire_pulse_attempt),
        .xy2_start_o          (xy2_start),
        .xy2_ctrl_o           (xy2_ctrl),
        .xy2_x_o              (xy2_x),
        .xy2_y_o              (xy2_y),
        .laser_gate_o         (laser_gate_o),
        .laser_power_dac_o    (laser_power_dac_o),
        .hifu_start_o         (hifu_start),
        .hifu_gate_o          (hifu_gate),
        .hifu_ch_a_o          (hifu_ch_a),
        .hifu_ch_b_o          (hifu_ch_b),
        .hifu_ch_c_o          (hifu_ch_c),
        .canfd_start_o        (canfd_start),
        .canfd_gate_o         (canfd_gate),
        .canfd_submode_o      (canfd_submode),
        .canfd_ch_a_o         (canfd_ch_a),
        .canfd_ch_b_o         (canfd_ch_b),
        .canfd_ch_c_o         (canfd_ch_c),
        .piezo_gate_o         (piezo_gate_o),
        .piezo_dac_a_o        (piezo_dac_a_o),
        .piezo_dac_b_o        (piezo_dac_b_o),
        .piezo_dac_c_o        (piezo_dac_c_o),
        .piezo_dac_sclk_o     (piezo_dac_sclk_o),
        .piezo_dac_sync_n_o   (piezo_dac_sync_n_o),
        .piezo_dac_sdin_o     (piezo_dac_sdin_o),
        .ire_start_o          (ire_start),
        .ire_gate_o           (ire_gate),
        .ire_ch_a_o           (ire_ch_a),
        .ire_ch_b_o           (ire_ch_b),
        .ire_ch_c_o           (ire_ch_c),
        .fluidics_gate_o      (fluidics_gate_o),
        .fluidics_pwm_a_o     (fluidics_pwm_a_o),
        .fluidics_pwm_b_o     (fluidics_pwm_b_o),
        .fluidics_pwm_c_o     (fluidics_pwm_c_o),
        .fluidics_pwm_pin_a_o (fluidics_pwm_pin_a_o),
        .fluidics_pwm_pin_b_o (fluidics_pwm_pin_b_o),
        .fluidics_pwm_pin_c_o (fluidics_pwm_pin_c_o)
    );

    sc_xy2_100_phy #(
        .HALF_BIT_CYCLES (XY2_HALF_BIT_P)
    ) u_xy2_phy (
        .clk         (clk),
        .rst_n       (rst_n),
        .start_i     (xy2_start),
        .ctrl_i      (xy2_ctrl),
        .x_data_i    (xy2_x),
        .y_data_i    (xy2_y),
        .busy_o      (xy2_busy),
        .sendclk_o   (xy2_sendclk_o),
        .sync_o      (xy2_sync_o),
        .chx_o       (xy2_chx_o),
        .chy_o       (xy2_chy_o),
        .status_rx_i (xy2_status_rx_i),
        .galvo_err_o (galvo_err)
    );

    sc_hifu_spi_phy #(
        .HALF_BIT_CYCLES (HIFU_HALF_BIT_P)
    ) u_hifu_phy (
        .clk               (clk),
        .rst_n             (rst_n),
        .start_i           (hifu_start),
        .gate_i            (hifu_gate),
        .ch_a_i            (hifu_ch_a),
        .ch_b_i            (hifu_ch_b),
        .ch_c_i            (hifu_ch_c),
        .interlock_ok_i    (interlock_ok),
        .actuation_allow_i (laser_gate_allow),
        .idle_clear_i      (pacer_idle_tick),
        .busy_o            (hifu_busy),
        .hifu_spi_cs_n_o   (hifu_spi_cs_n_o),
        .hifu_spi_sclk_o   (hifu_spi_sclk_o),
        .hifu_spi_mosi_o   (hifu_spi_mosi_o),
        .hifu_rf_gate_o    (hifu_rf_gate_o),
        .hifu_crowbar_n_o  (hifu_crowbar_n_o)
    );

    sc_robot_canfd_phy #(
        .BIT_CYCLES (CANFD_BIT_CYCLES_P)
    ) u_canfd_phy (
        .clk                       (clk),
        .rst_n                     (rst_n),
        .start_i                   (canfd_start),
        .gate_i                    (canfd_gate),
        .submode_i                 (canfd_submode),
        .ch_a_i                    (canfd_ch_a),
        .ch_b_i                    (canfd_ch_b),
        .ch_c_i                    (canfd_ch_c),
        .arm_req_i                 (arm_req),
        .interlock_ok_i            (interlock_ok),
        .idle_clear_i              (pacer_idle_tick),
        .busy_o                    (canfd_busy),
        .canfd_tx_o                (canfd_tx_o),
        .robot_brake_release_24v_o (robot_brake_release_24v_o),
        .servo_velocity_cmd_o      (servo_velocity_cmd_o)
    );

    sc_ire_hv_phy u_ire_phy (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .pulse_attempt_i       (ire_pulse_attempt),
        .start_i               (ire_start),
        .gate_i                (ire_gate),
        .ch_a_i                (ire_ch_a),
        .ch_b_i                (ire_ch_b),
        .ch_c_i                (ire_ch_c),
        .interlock_ok_i        (interlock_ok),
        .actuation_allow_i     (laser_gate_allow),
        .ecg_rwave_window_ok_i (ecg_rwave_ok_i),
        .idle_clear_i          (pacer_idle_tick),
        .ire_hv_pulse_o        (ire_hv_pulse_o),
        .ire_electrode_mask_o  (ire_electrode_mask_o),
        .ire_hv_dac_o          (ire_hv_dac_o),
        .ecg_window_err_o      (ecg_window_err)
    );

    sc_safety_saf01 #(
        .SHUTTER_MAX_CYCLES_P (SHUTTER_MAX_CYCLES_P)
    ) u_safety (
        .clk                     (clk),
        .rst_n                   (rst_n),
        .arm_req_i               (arm_req),
        .laser_en_req_i          (laser_en_req),
        .reset_interlock_i       (reset_interlock),
        .watchdog_kick_i         (watchdog_kick),
        .watchdog_limit_cycles_i (WATCHDOG_CYCLES_P),
        .estop_closed_ok_i       (estop_closed_ok_i),
        .brake_locked_ok_i       (brake_locked_ok_i),
        .fiber_ok_i              (fiber_ok_i),
        .foot_pedal_i            (foot_pedal_i),
        .motion_disp_um_i        (motion_disp_sw),
        .motion_limit_um_i       (motion_limit_um),
        .galvo_pos_err_i         (galvo_err),
        .shutter_closed_sensor_i (shutter_closed_sensor_i),
        .min_sdf_um_i            (min_sdf_um),
        .safety_floor_um_i       (safety_floor_um),
        .frame_parity_err_i      (saf_frame_parity_err),
        .fifo_underrun_err_i     (fifo_underrun_err),
        .ecg_window_err_i        (ecg_window_err),
        .interlock_ok_o          (interlock_ok),
        .shutter_state_o         (shutter_state),
        .aom_rf_state_o          (aom_rf_state),
        .latched_cause_o         (latched_cause),
        .laser_gate_allow_o      (laser_gate_allow),
        .shutter_24v_en_o        (shutter_24v_en_o),
        .fault_clk_delta_o       (fault_clk_delta)
    );

endmodule : sc_fpga_top
