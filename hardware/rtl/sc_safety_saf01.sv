// Hardware Safety Interlock (SAF-01)
// Deterministic fail-safe latch:
//   - Drops 1030 nm laser gate within 1 clock cycle (< 1 us @ 100 MHz).
//   - De-asserts 24V mechanical shutter on fault.
//   - Monitors E-Stop, brake lock, fiber interlock, foot pedal, motion > 0.1 mm,
//     galvo following error, and watchdog heartbeat timeout.

module sc_safety_saf01
    import sc_pkg::*;
(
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
    input  logic [31:0]      motion_disp_um_i,      // Tissue displacement in microns
    input  logic             galvo_pos_err_i,       // 1 = following error exceeded

    // Safe Outputs
    output logic             interlock_ok_o,
    output shutter_state_t   shutter_state_o,
    output interlock_cause_t latched_cause_o,
    output logic             laser_gate_allow_o,    // Combinational/1-cycle safe gate
    output logic             shutter_24v_en_o       // 24V shutter coil enable
);

    logic [31:0] wd_counter;
    logic        wd_timed_out;
    logic        fault_active;
    logic        any_hw_fault;
    interlock_cause_t next_cause;

    // Immediate hardware fault detection
    always_comb begin
        any_hw_fault = 1'b0;
        next_cause   = CAUSE_NONE;

        if (!estop_closed_ok_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_E_STOP_BUTTON;
        end else if (!brake_locked_ok_i || (motion_disp_um_i > MAX_MOTION_UM)) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_MOTION_WATCHDOG;
        end else if (!fiber_ok_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_OPTICAL_FIBER_BREAK;
        end else if (galvo_pos_err_i) begin
            any_hw_fault = 1'b1;
            next_cause   = CAUSE_GALVO_POSITION_ERROR;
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
            wd_counter      <= WATCHDOG_CYCLES;
            wd_timed_out    <= 1'b0;
            fault_active    <= 1'b0;
            latched_cause_o <= CAUSE_NONE;
        end else begin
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
                    latched_cause_o <= next_cause;
                end
            end else if (reset_interlock_i) begin
                fault_active    <= 1'b0;
                latched_cause_o <= CAUSE_NONE;
            end
        end
    end

    assign interlock_ok_o = !fault_active && !any_hw_fault;

    // Immediate (< 1 cycle = 10 ns @ 100 MHz) laser gate cutoff
    assign laser_gate_allow_o = interlock_ok_o && arm_req_i && laser_en_req_i && foot_pedal_i;
    assign shutter_24v_en_o   = interlock_ok_o && arm_req_i;

    always_comb begin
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
