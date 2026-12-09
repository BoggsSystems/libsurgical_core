#pragma once

#include "surgical_core/robotics/ethercat_types.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace SurgicalCore::Robotics {

/// Virtual 6-Axis CiA 402 EtherCAT Slave Twin answering raw 0x88A4 frames, stepping
/// CiA 402 state machines + CSP/CST servo dynamics, modeling DC SYNC0, and supporting fault injection.
class VirtualCia402SixAxisSlaveTwin {
public:
    explicit VirtualCia402SixAxisSlaveTwin(
        double dc_clock_ppm_drift = 120.0,
        int32_t following_error_limit_counts = 5000);

    /// Processes a raw Layer-2 0x88A4 EtherCAT frame and populates the response frame with updated WKC.
    bool process_frame(const std::vector<uint8_t>& rx_raw, std::vector<uint8_t>& tx_raw);

    /// Advances the slave's DC clock and axis dynamics independently if needed.
    void step_dc_clock(uint64_t elapsed_master_ns) noexcept;

    // Fault Injection Controls
    void inject_drive_fault(size_t axis_index, uint8_t error_code = 0x23U);
    void inject_wkc_drop(uint16_t forced_wkc, uint32_t frame_count = 1);
    void inject_following_error(size_t axis_index, int32_t injected_error_counts);
    void clear_fault_injections();

    [[nodiscard]] Cia402State axis_state(size_t axis_index) const noexcept;
    [[nodiscard]] int32_t axis_position_counts(size_t axis_index) const noexcept;
    [[nodiscard]] int16_t axis_torque_per_thousand(size_t axis_index) const noexcept;
    [[nodiscard]] uint16_t configured_station_address() const noexcept { return station_address_; }
    [[nodiscard]] uint32_t sync0_cycle_ns() const noexcept { return sync0_cycle_ns_; }
    [[nodiscard]] uint64_t slave_dc_time_ns() const noexcept { return slave_dc_time_ns_; }

private:
    struct AxisTwinState {
        Cia402State cia_state{Cia402State::SwitchOnDisabled};
        Cia402ModeOfOperation mode{Cia402ModeOfOperation::NoMode};
        int32_t position_counts{0};
        double velocity_counts_s{0.0};
        int16_t actual_torque{0};
        int16_t following_error{0};
        uint8_t error_flags{0};
        bool injected_fault{false};
        int32_t injected_following_err{0};

        [[nodiscard]] uint16_t build_statusword() const noexcept;
        void step_state_machine(uint16_t controlword) noexcept;
        void step_dynamics(const AxisCommand& cmd, double dt_s, int32_t following_limit) noexcept;
    };

    std::array<AxisTwinState, NUM_ROBOT_AXES> axes_{};
    uint16_t station_address_{0x0000U};
    uint16_t al_status_{0x0001U}; // INIT
    uint32_t sync0_cycle_ns_{500000U};
    uint64_t slave_dc_time_ns_{1'000'000'000ULL};
    double dc_clock_ppm_drift_{120.0};
    int32_t following_error_limit_counts_{5000};

    uint32_t wkc_drop_remaining_{0};
    uint16_t wkc_drop_value_{0};
};

} // namespace SurgicalCore::Robotics
