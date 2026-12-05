// SmartMohs FPGA Top-Level (Vivado Synthesis + Verilator C++ Harness)
// Integrates BAR0 AXI4-Lite registers, 64-bit Galvo FIFO, 20 kHz pacer,
// 2 MHz XY2-100 PHY (GLV-01), and SAF-01 hardware safety interlock.

module sc_fpga_top
    import sc_pkg::*;
#(
    parameter int unsigned PACER_CYCLES_P      = PACER_CYCLES,
    parameter int unsigned XY2_HALF_BIT_P      = XY2_HALF_BIT_CYCLES,
    parameter int unsigned WATCHDOG_CYCLES_P   = WATCHDOG_CYCLES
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

    // XY2-100 Differential PHY Pins (GLV-01)
    output logic        xy2_sendclk_o,
    output logic        xy2_sync_o,
    output logic        xy2_chx_o,
    output logic        xy2_chy_o,
    input  logic        xy2_status_rx_i,

    // 1030 nm Laser & 24V Shutter Actuators (SAF-01)
    output logic        laser_gate_o,
    output logic [15:0] laser_power_dac_o,
    output logic        shutter_24v_en_o
);

    logic             arm_req;
    logic             laser_en_req;
    logic             reset_interlock;
    logic             watchdog_kick;
    logic [31:0]      motion_disp_sw;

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

    logic             interlock_ok;
    shutter_state_t   shutter_state;
    interlock_cause_t latched_cause;
    logic             laser_gate_allow;

    logic             xy2_start;
    logic [2:0]       xy2_ctrl;
    logic [15:0]      xy2_x;
    logic [15:0]      xy2_y;
    logic             xy2_busy;
    logic             galvo_err;

    logic [31:0]      energy_delivered_uj;
    logic [31:0]      vaporized_voxels;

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
        .motion_disp_sw_o      (motion_disp_sw),
        .fifo_flush_o          (fifo_flush),
        .fifo_push_valid_o     (fifo_push_valid),
        .fifo_push_data_o      (fifo_push_data),
        .interlock_ok_i        (interlock_ok),
        .laser_active_i        (laser_gate_o),
        .shutter_state_i       (shutter_state),
        .latched_cause_i       (latched_cause),
        .estop_closed_ok_i     (estop_closed_ok_i),
        .fifo_empty_i          (fifo_empty),
        .fifo_full_i           (fifo_full),
        .fifo_head_i           (fifo_head),
        .fifo_tail_i           (fifo_tail),
        .fifo_depth_i          (fifo_depth),
        .crater_depth_um_i     (32'd0),
        .energy_delivered_uj_i (energy_delivered_uj),
        .vaporized_voxels_i    (vaporized_voxels)
    );

    sc_galvo_fifo #(
        .DEPTH  (1024),
        .DATA_W (64)
    ) u_fifo (
        .clk          (clk),
        .rst_n        (rst_n),
        .flush_i      (fifo_flush),
        .push_valid_i (fifo_push_valid),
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
        .fifo_valid_i          (fifo_pop_valid),
        .fifo_frame_i          (galvo_frame_t'(fifo_pop_data)),
        .fifo_pop_o            (fifo_pop_ready),
        .xy2_start_o           (xy2_start),
        .xy2_ctrl_o            (xy2_ctrl),
        .xy2_x_o               (xy2_x),
        .xy2_y_o               (xy2_y),
        .laser_gate_o          (laser_gate_o),
        .power_dac_o           (laser_power_dac_o),
        .energy_delivered_uj_o (energy_delivered_uj),
        .vaporized_voxels_o    (vaporized_voxels)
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

    sc_safety_saf01 u_safety (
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
        .galvo_pos_err_i         (galvo_err),
        .interlock_ok_o          (interlock_ok),
        .shutter_state_o         (shutter_state),
        .latched_cause_o         (latched_cause),
        .laser_gate_allow_o      (laser_gate_allow),
        .shutter_24v_en_o        (shutter_24v_en_o)
    );

endmodule : sc_fpga_top
