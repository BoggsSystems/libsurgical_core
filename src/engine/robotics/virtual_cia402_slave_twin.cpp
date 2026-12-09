#include "surgical_core/robotics/virtual_cia402_slave_twin.hpp"

#include <algorithm>
#include <cmath>

namespace SurgicalCore::Robotics {

VirtualCia402SixAxisSlaveTwin::VirtualCia402SixAxisSlaveTwin(
    double dc_clock_ppm_drift,
    int32_t following_error_limit_counts)
    : dc_clock_ppm_drift_(dc_clock_ppm_drift)
    , following_error_limit_counts_(following_error_limit_counts) {}

uint16_t VirtualCia402SixAxisSlaveTwin::AxisTwinState::build_statusword() const noexcept {
    uint16_t sw = 0;
    switch (cia_state) {
        case Cia402State::NotReadyToSwitchOn:
            sw = 0x0000U;
            break;
        case Cia402State::SwitchOnDisabled:
            sw = Cia402StatuswordBits::SwitchOnDisabled; // 0x0040
            break;
        case Cia402State::ReadyToSwitchOn:
            sw = Cia402StatuswordBits::ReadyToSwitchOn | Cia402StatuswordBits::QuickStopInactive; // 0x0021
            break;
        case Cia402State::SwitchedOn:
            sw = Cia402StatuswordBits::ReadyToSwitchOn |
                 Cia402StatuswordBits::SwitchedOn |
                 Cia402StatuswordBits::VoltageEnabled |
                 Cia402StatuswordBits::QuickStopInactive; // 0x0033
            break;
        case Cia402State::OperationEnabled:
            sw = Cia402StatuswordBits::ReadyToSwitchOn |
                 Cia402StatuswordBits::SwitchedOn |
                 Cia402StatuswordBits::OperationEnabled |
                 Cia402StatuswordBits::VoltageEnabled |
                 Cia402StatuswordBits::QuickStopInactive |
                 Cia402StatuswordBits::TargetReached; // 0x0437
            break;
        case Cia402State::QuickStopActive:
            sw = Cia402StatuswordBits::ReadyToSwitchOn |
                 Cia402StatuswordBits::SwitchedOn |
                 Cia402StatuswordBits::OperationEnabled |
                 Cia402StatuswordBits::VoltageEnabled; // 0x0017 (bit5=0 => QuickStopActive)
            break;
        case Cia402State::FaultReactionActive:
            sw = Cia402StatuswordBits::ReadyToSwitchOn |
                 Cia402StatuswordBits::SwitchedOn |
                 Cia402StatuswordBits::OperationEnabled |
                 Cia402StatuswordBits::Fault; // 0x000F
            break;
        case Cia402State::Fault:
            sw = Cia402StatuswordBits::Fault; // 0x0008
            break;
    }
    if (injected_following_err != 0) {
        sw |= Cia402StatuswordBits::FollowingError;
    }
    return sw;
}

void VirtualCia402SixAxisSlaveTwin::AxisTwinState::step_state_machine(uint16_t controlword) noexcept {
    if (injected_fault) {
        cia_state = Cia402State::Fault;
        return;
    }

    const bool fault_reset = (controlword & 0x0080U) != 0U;
    if (cia_state == Cia402State::Fault) {
        if (fault_reset) {
            error_flags = 0;
            injected_following_err = 0;
            following_error = 0;
            cia_state = Cia402State::SwitchOnDisabled;
        }
        return;
    }

    const bool switch_on = (controlword & 0x0001U) != 0U;
    const bool enable_voltage = (controlword & 0x0002U) != 0U;
    const bool quick_stop = (controlword & 0x0004U) != 0U;
    const bool enable_op = (controlword & 0x0008U) != 0U;

    if (!enable_voltage) {
        cia_state = Cia402State::SwitchOnDisabled;
        return;
    }

    if (!quick_stop) {
        if (cia_state == Cia402State::OperationEnabled || cia_state == Cia402State::QuickStopActive) {
            cia_state = Cia402State::QuickStopActive;
            velocity_counts_s = 0.0;
            actual_torque = 0;
        } else {
            cia_state = Cia402State::SwitchOnDisabled;
        }
        return;
    }

    // Standard CiA 402 transitions for Shutdown (0x0006), SwitchOn (0x0007), EnableOperation (0x000F)
    switch (cia_state) {
        case Cia402State::NotReadyToSwitchOn:
        case Cia402State::SwitchOnDisabled:
            if (!switch_on) {
                cia_state = Cia402State::ReadyToSwitchOn;
            }
            break;
        case Cia402State::ReadyToSwitchOn:
            if (switch_on) {
                cia_state = Cia402State::SwitchedOn;
            }
            break;
        case Cia402State::SwitchedOn:
            if (!switch_on) {
                cia_state = Cia402State::ReadyToSwitchOn;
            } else if (enable_op) {
                cia_state = Cia402State::OperationEnabled;
            }
            break;
        case Cia402State::OperationEnabled:
            if (!switch_on) {
                cia_state = Cia402State::ReadyToSwitchOn;
            } else if (!enable_op) {
                cia_state = Cia402State::SwitchedOn;
            }
            break;
        case Cia402State::QuickStopActive:
            if (!switch_on) {
                cia_state = Cia402State::ReadyToSwitchOn;
            }
            break;
        default:
            break;
    }
}

void VirtualCia402SixAxisSlaveTwin::AxisTwinState::step_dynamics(
    const AxisCommand& cmd,
    double dt_s,
    int32_t following_limit) noexcept
{
    mode = cmd.mode;
    if (cia_state != Cia402State::OperationEnabled) {
        velocity_counts_s = 0.0;
        actual_torque = 0;
        return;
    }

    if (injected_following_err != 0) {
        following_error = static_cast<int16_t>(std::clamp<int32_t>(injected_following_err, -32767, 32767));
        if (std::abs(injected_following_err) > following_limit) {
            error_flags = 0x86U; // CiA 402 Following Error
            cia_state = Cia402State::Fault;
            return;
        }
    }

    if (cmd.mode == Cia402ModeOfOperation::CyclicSynchronousPosition) {
        const int32_t err = cmd.target_position_counts - position_counts;
        if (std::abs(err) > following_limit) {
            following_error = static_cast<int16_t>(std::clamp<int32_t>(err, -32767, 32767));
            error_flags = 0x86U;
            cia_state = Cia402State::Fault;
            return;
        }
        velocity_counts_s = static_cast<double>(err) / std::max(dt_s, 1e-6);
        position_counts = cmd.target_position_counts;
        following_error = 0;
        actual_torque = static_cast<int16_t>(std::clamp<int32_t>(err / 4 + cmd.torque_offset_per_thousand, -1000, 1000));
    } else if (cmd.mode == Cia402ModeOfOperation::CyclicSynchronousTorque) {
        const int32_t total_tq = static_cast<int32_t>(cmd.target_torque_per_thousand) +
                                 static_cast<int32_t>(cmd.torque_offset_per_thousand);
        actual_torque = static_cast<int16_t>(std::clamp<int32_t>(total_tq, -2000, 2000));
        const double accel = static_cast<double>(actual_torque) * 120.0 - 2.5 * velocity_counts_s;
        velocity_counts_s += accel * dt_s;
        position_counts += static_cast<int32_t>(std::llround(velocity_counts_s * dt_s));
        following_error = 0;
    }
}

void VirtualCia402SixAxisSlaveTwin::step_dc_clock(uint64_t elapsed_master_ns) noexcept {
    const double scale = 1.0 + (dc_clock_ppm_drift_ * 1e-6);
    slave_dc_time_ns_ += static_cast<uint64_t>(std::llround(static_cast<double>(elapsed_master_ns) * scale));
}

bool VirtualCia402SixAxisSlaveTwin::process_frame(
    const std::vector<uint8_t>& rx_raw,
    std::vector<uint8_t>& tx_raw)
{
    EtherCatFrame frame;
    if (!EtherCatFrameCodec::decode(rx_raw, frame)) {
        return false;
    }

    for (auto& dg : frame.datagrams) {
        switch (dg.cmd) {
            case EtherCatCommand::APRD: {
                const uint16_t ado = EtherCatDatagram::ado(dg.addr);
                if (ado == ETHERCAT_REG_AL_STATUS && dg.data.size() >= 2) {
                    dg.data[0] = static_cast<uint8_t>(al_status_ & 0xFFU);
                    dg.data[1] = static_cast<uint8_t>((al_status_ >> 8) & 0xFFU);
                }
                dg.wkc = static_cast<uint16_t>(dg.wkc + 1U);
                break;
            }
            case EtherCatCommand::FPWR: {
                const uint16_t ado = EtherCatDatagram::ado(dg.addr);
                if (ado == ETHERCAT_REG_STATION_ADDR && dg.data.size() >= 2) {
                    station_address_ = static_cast<uint16_t>(dg.data[0]) |
                                       (static_cast<uint16_t>(dg.data[1]) << 8);
                    al_status_ = 0x0008U; // OP
                } else if (ado == ETHERCAT_DC_REG_SYNC0_CYCLE && dg.data.size() >= 4) {
                    sync0_cycle_ns_ = static_cast<uint32_t>(dg.data[0]) |
                                      (static_cast<uint32_t>(dg.data[1]) << 8) |
                                      (static_cast<uint32_t>(dg.data[2]) << 16) |
                                      (static_cast<uint32_t>(dg.data[3]) << 24);
                }
                dg.wkc = static_cast<uint16_t>(dg.wkc + 1U);
                break;
            }
            case EtherCatCommand::FPRD: {
                const uint16_t ado = EtherCatDatagram::ado(dg.addr);
                if (ado == ETHERCAT_DC_REG_SYS_TIME && dg.data.size() >= 8) {
                    for (size_t b = 0; b < 8; ++b) {
                        dg.data[b] = static_cast<uint8_t>((slave_dc_time_ns_ >> (b * 8U)) & 0xFFU);
                    }
                }
                dg.wkc = static_cast<uint16_t>(dg.wkc + 1U);
                break;
            }
            case EtherCatCommand::LRW: {
                if (dg.data.size() < TOTAL_PDO_BYTES) {
                    return false;
                }
                step_dc_clock(sync0_cycle_ns_);
                const double dt_s = static_cast<double>(sync0_cycle_ns_) * 1e-9;

                std::array<AxisCommand, NUM_ROBOT_AXES> cmds{};
                unpack_axis_rx_pdo(dg.data.data(), cmds);

                std::array<AxisFeedback, NUM_ROBOT_AXES> fb{};
                for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
                    axes_[i].step_state_machine(cmds[i].controlword);
                    axes_[i].step_dynamics(cmds[i], dt_s, following_error_limit_counts_);

                    fb[i].statusword = axes_[i].build_statusword();
                    fb[i].state = decode_cia402_state(fb[i].statusword);
                    fb[i].mode_display = axes_[i].mode;
                    fb[i].error_flags = axes_[i].error_flags;
                    fb[i].actual_position_counts = axes_[i].position_counts;
                    fb[i].actual_torque_per_thousand = axes_[i].actual_torque;
                    fb[i].following_error_counts = axes_[i].following_error;
                }

                pack_axis_tx_pdo(fb, dg.data.data());
                if (wkc_drop_remaining_ > 0) {
                    dg.wkc = wkc_drop_value_;
                    --wkc_drop_remaining_;
                } else {
                    dg.wkc = static_cast<uint16_t>(dg.wkc + 3U);
                }
                break;
            }
            default:
                dg.wkc = static_cast<uint16_t>(dg.wkc + 1U);
                break;
        }
    }

    std::swap(frame.src_mac, frame.dst_mac);
    tx_raw = EtherCatFrameCodec::encode(frame);
    return true;
}

void VirtualCia402SixAxisSlaveTwin::inject_drive_fault(size_t axis_index, uint8_t error_code) {
    if (axis_index < NUM_ROBOT_AXES) {
        axes_[axis_index].injected_fault = true;
        axes_[axis_index].error_flags = error_code;
        axes_[axis_index].cia_state = Cia402State::Fault;
    }
}

void VirtualCia402SixAxisSlaveTwin::inject_wkc_drop(uint16_t forced_wkc, uint32_t frame_count) {
    wkc_drop_value_ = forced_wkc;
    wkc_drop_remaining_ = frame_count;
}

void VirtualCia402SixAxisSlaveTwin::inject_following_error(size_t axis_index, int32_t injected_error_counts) {
    if (axis_index < NUM_ROBOT_AXES) {
        axes_[axis_index].injected_following_err = injected_error_counts;
    }
}

void VirtualCia402SixAxisSlaveTwin::clear_fault_injections() {
    wkc_drop_remaining_ = 0;
    for (auto& ax : axes_) {
        ax.injected_fault = false;
        ax.injected_following_err = 0;
        ax.error_flags = 0;
        ax.following_error = 0;
        if (ax.cia_state == Cia402State::Fault) {
            ax.cia_state = Cia402State::SwitchOnDisabled;
        }
    }
}

Cia402State VirtualCia402SixAxisSlaveTwin::axis_state(size_t axis_index) const noexcept {
    return (axis_index < NUM_ROBOT_AXES) ? axes_[axis_index].cia_state : Cia402State::NotReadyToSwitchOn;
}

int32_t VirtualCia402SixAxisSlaveTwin::axis_position_counts(size_t axis_index) const noexcept {
    return (axis_index < NUM_ROBOT_AXES) ? axes_[axis_index].position_counts : 0;
}

int16_t VirtualCia402SixAxisSlaveTwin::axis_torque_per_thousand(size_t axis_index) const noexcept {
    return (axis_index < NUM_ROBOT_AXES) ? axes_[axis_index].actual_torque : 0;
}

} // namespace SurgicalCore::Robotics
