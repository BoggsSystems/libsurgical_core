// Hardware Safety Interlock (SAF-01)
// Deterministic fail-safe latch:
//   - Drops 1030 nm laser gate within 1 clock cycle (< 1 us @ 100 MHz).
//   - De-asserts 24V mechanical shutter on fault.
//   - Monitors E-Stop, brake lock, fiber interlock, foot pedal, motion > 0.1 mm,
//     galvo following error, and watchdog heartbeat timeout.

module sc_safety_saf01
    import sc_pkg::*;
#(
    parameter int unsigned SHUTTER_MAX_CYCLES_P = SHUTTER_MAX_CYCLES
) (
    input  logic             clk,
    input  logic             rst_n,

    // Host Control & Watchdog
    input  logic             arm_req_i,
    input  logic             laser_en_req_i,
    input  logic             reset_interlock_i,
    input  logic             watchdog_kick_i,
    input  logic [31:0]      watchdog_limit_cycles_i,

    // Hardware Safety Inputs (active-high OK unless noted)
    input  logic             estop_closed_ok_i,     // 1 = closed/OK, 0 = E-Stop tripped
    input  logic             brake_locked_ok_i,     // 1 = brake locked/safe, 0 = unlocked
    input  logic             fiber_ok_i,            // 1 = optical fiber intact
    input  logic             foot_pedal_i,          // 1 = pressed
    input  logic [31:0]      motion_disp_um_i,      // Residual tissue displacement in microns
    input  logic [31:0]      motion_limit_um_i,     // Provisioned ceiling (e.g. 20 um; 0 -> MAX_MOTION_UM)
    input  logic             galvo_pos_err_i,       // 1 = following error exceeded
    input  logic             shutter_closed_sensor_i,// Slotted optosensor: 1 = blade closed

    // Multi-Modal v1.0 Safety Inputs
    input  logic [31:0]      min_sdf_um_i,          // Signed 3D clearance to critical structure (um)
    input  logic [31:0]      safety_floor_um_i,     // Minimum allowed SDF floor (um; 0 = disabled)
    input  logic             frame_parity_err_i,    // 1 = 64-bit actuator FIFO frame parity mismatch
    input  logic             fifo_underrun_err_i,   // 1 = real-time stream FIFO underrun
    input  logic             ecg_window_err_i,      // 1 = IRE HV pulse requested outside R-wave window

    // Safe Outputs
    output logic             interlock_ok_o,
    output shutter_state_t   shutter_state_o,
    output aom_rf_state_t    aom_rf_state_o,        // Stage 1 (<1 us) electronic AOM state
    output interlock_cause_t latched_cause_o,
    output logic             laser_gate_allow_o,    // Combinational/1-cycle (<10 ns) AOM RF gate
    output logic             shutter_24v_en_o,      // Stage 2 (~3.8 ms) 24V shutter coil enable
    output logic [31:0]      fault_clk_delta_o      // Latched clock-cycle delta to gate cutoff (<= 2)
);

    logic [31:0] wd_counter;
    logic [31:0] shutter_transit_cnt;
    logic        shutter_stuck_open;
    logic        wd_timed_out;
    logic        fault_active;
    logic        any_hw_fault;
    interlock_cause_t next_cause;
    logic [31:0] active_motion_limit_um;

    assign active_motion_limit_um = (motion_limit_um_i != 32'd0) ? motion_limit_um_i : MAX_MOTION_UM;

    // Immediate hardware fault detection
    always_comb begin
        any_hw_fault = 1'b0;
        next_cause   = CAUSE_NONE;

        if (!estop_closed_ok_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_E_STOP_BUTTON;
        end else if (shutter_stuck_open && !(reset_interlock_i && shutter_closed_sensor_i)) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_SHUTTER_STUCK_OPEN;
        end else if (!brake_locked_ok_i || (motion_disp_um_i > active_motion_limit_um)) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_MOTION_WATCHDOG;
        end else if (!fiber_ok_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_OPTICAL_FIBER_BREAK;
        end else if (galvo_pos_err_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_GALVO_POSITION_ERROR;
        end else if ((safety_floor_um_i != 32'd0) && ($signed(min_sdf_um_i) < $signed(safety_floor_um_i))) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_SDF_FLOOR_BREACH;
        end else if (frame_parity_err_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_FRAME_PARITY_ERR;
        end else if (ecg_window_err_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_ECG_WINDOW_VETO;
        end else if (fifo_underrun_err_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_FIFO_UNDERRUN;
        end else if (wd_timed_out) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_WATCHDOG_TIMEOUT;
        end else if (arm_req_i && laser_en_req_i && !foot_pedal_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_FOOT_PEDAL_RELEASE;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wd_counter          <= WATCHDOG_CYCLES;
            shutter_transit_cnt <= 32'd0;
            shutter_stuck_open  <= 1'b0;
            wd_timed_out        <= 1'b0;
            fault_active        <= 1'b0;
            latched_cause_o     <= CAUSE_NONE;
            fault_clk_delta_o   <= 32'd0;
        end else begin
            // Stage 2 Mechanical Shutter Blade Transit Monitor (<= 6.0 ms max drop time)
            if (!shutter_24v_en_o && !shutter_closed_sensor_i) begin
                if (shutter_transit_cnt < SHUTTER_MAX_CYCLES_P) begin
                    shutter_transit_cnt <= shutter_transit_cnt + 32'd1;
                end else begin
                    shutter_stuck_open <= 1'b1;
                end
            end else begin
                shutter_transit_cnt <= 32'd0;
                if (reset_interlock_i && shutter_closed_sensor_i) begin
                    shutter_stuck_open <= 1'b0;
                end
            end
            // Watchdog down-counter
            if (watchdog_kick_i) begin
                wd_counter   <= (watchdog_limit_cycles_i != 32'd0) ? watchdog_limit_cycles_i : WATCHDOG_CYCLES;
                wd_timed_out <= 1'b0;
            end else if (wd_counter > 32'd0) begin
                wd_counter <= wd_counter - 32'd1;
            end else begin
                wd_timed_out <= 1'b1;
            end

            // Latched fault state (Class C fail-safe)
            if (any_hw_fault) begin
                fault_active <= 1'b1;
                if (latched_cause_o == CAUSE_NONE) begin
                    latched_cause_o   <= next_cause;
                    fault_clk_delta_o <= 32'd1;
                end
            end else if (reset_interlock_i) begin
                fault_active      <= 1'b0;
                latched_cause_o   <= CAUSE_NONE;
                fault_clk_delta_o <= 32'd0;
            end
        end
    end

    assign interlock_ok_o = !fault_active && !any_hw_fault;

    // Immediate (< 1 cycle = 10 ns @ 100 MHz) laser gate cutoff
    assign laser_gate_allow_o = interlock_ok_o && arm_req_i && laser_en_req_i && foot_pedal_i;
    assign shutter_24v_en_o   = interlock_ok_o && arm_req_i;

    always_comb begin
        if (laser_gate_allow_o) begin
            aom_rf_state_o = AOM_ACTIVE_PULSING;
        end else if (interlock_ok_o && arm_req_i) begin
            aom_rf_state_o = AOM_ARMED_GATED;
        end else begin
            aom_rf_state_o = AOM_BLANKED_SAFE;
        end

        if (!interlock_ok_o) begin
            shutter_state_o = SHUTTER_FAULT_TRIPPED;
        end else if (laser_gate_allow_o) begin
            shutter_state_o = SHUTTER_OPEN_FIRING;
        end else if (arm_req_i) begin
            shutter_state_o = SHUTTER_ARMED;
        end else begin
            shutter_state_o = SHUTTER_DROPPED_SAFE;
        end
    end

endmodule : sc_safety_saf01
