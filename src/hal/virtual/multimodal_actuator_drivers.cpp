#include "multimodal_actuator_drivers.hpp"
#include <algorithm>
#include <cmath>

namespace SurgicalCore::HAL {

MultimodalActuatorDriverBase::MultimodalActuatorDriverBase(
    std::string name,
    ActuatorPhyId phy,
    uint32_t pacer_hz,
    uint8_t default_submode)
    : name_(std::move(name)),
      phy_(phy),
      pacer_hz_(pacer_hz),
      default_submode_(default_submode)
{
}

PackedActuatorFrame MultimodalActuatorDriverBase::pack_setpoint(const ActuatorSetpoint& setpoint) {
    const uint8_t seq = static_cast<uint8_t>(rolling_seq_.fetch_add(1, std::memory_order_relaxed) & 0x3FU);
    const uint8_t submode = (setpoint.phy_submode != 0) ? setpoint.phy_submode : default_submode_;
    return ActuatorFramePacker::pack(
        phy_,
        seq,
        setpoint.ch_a,
        setpoint.ch_b,
        setpoint.ch_c,
        setpoint.actuation_gate,
        setpoint.is_positive_margin,
        submode
    );
}

bool MultimodalActuatorDriverBase::push_to_fpga(IFPGABus& fpga, const ActuatorSetpoint& setpoint) {
    if (!fpga.get_interlock_status().is_cleared) {
        return false;
    }

    const PackedActuatorFrame frame = pack_setpoint(setpoint);
    fpga.write_reg32(FPGARegisters::REG_FIFO_PUSH_LO, frame.lo());
    fpga.write_reg32(FPGARegisters::REG_FIFO_PUSH_HI, frame.hi());

    if (!fpga.get_interlock_status().is_cleared) {
        return false;
    }
    frames_pushed_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

void MultimodalActuatorDriverBase::configure_fpga_channel(
    IFPGABus& fpga,
    bool enable_parity_check,
    uint32_t sys_clk_hz) const
{
    if (pacer_hz_ > 0 && sys_clk_hz >= pacer_hz_) {
        fpga.write_reg32(FPGARegisters::REG_PACER_CYCLES, sys_clk_hz / pacer_hz_);
    }
    uint32_t mask = fpga.read_reg32(FPGARegisters::REG_ACTIVE_PHY_MASK);
    if (mask == 0xFFFFFFFFU) {
        mask = 0x0000003FU;
    }
    mask |= (1U << static_cast<uint8_t>(phy_));
    if (enable_parity_check) {
        mask |= 0x80000000U;
    }
    fpga.write_reg32(FPGARegisters::REG_ACTIVE_PHY_MASK, mask);
}

// ---------------------------------------------------------------------------
// Concrete Multi-Modal Actuator Drivers
// ---------------------------------------------------------------------------
Xy2GalvoActuatorDriver::Xy2GalvoActuatorDriver()
    : MultimodalActuatorDriverBase("XY2_100_FemtoLaser_Driver", ActuatorPhyId::XY2_100, 20000, 0x1)
{
}

ActuatorSetpoint Xy2GalvoActuatorDriver::make_optical_setpoint(
    float x_um,
    float y_um,
    float energy_uj,
    bool fire_gate,
    float field_half_span_um) noexcept
{
    const auto to_i16 = [field_half_span_um](float v) -> int16_t {
        if (field_half_span_um <= 0.0f) return 0;
        const float n = std::clamp(v / field_half_span_um, -1.0f, 1.0f);
        return static_cast<int16_t>(std::lround(n * 32767.0f));
    };
    ActuatorSetpoint sp{};
    sp.ch_a = to_i16(x_um);
    sp.ch_b = to_i16(y_um);
    sp.ch_c = static_cast<uint16_t>(std::clamp(std::lround(energy_uj), 0L, 65535L));
    sp.actuation_gate = fire_gate;
    sp.is_positive_margin = true;
    sp.phy_submode = 0x1;
    return sp;
}

HifuSpiActuatorDriver::HifuSpiActuatorDriver()
    : MultimodalActuatorDriverBase("PhasedArray_HIFU_SPI_Driver", ActuatorPhyId::HIFU_SPI, 10000, 0x0)
{
}

ActuatorSetpoint HifuSpiActuatorDriver::make_focal_setpoint(
    float focus_x_mm,
    float focus_y_mm,
    float acoustic_power_w,
    bool sonicate) noexcept
{
    // +/- 50 mm steering aperture -> int16 counts; 0..250 W -> uint16 tenths of Watts
    const auto steer_i16 = [](float mm) -> int16_t {
        const float n = std::clamp(mm / 50.0f, -1.0f, 1.0f);
        return static_cast<int16_t>(std::lround(n * 32767.0f));
    };
    ActuatorSetpoint sp{};
    sp.ch_a = steer_i16(focus_x_mm);
    sp.ch_b = steer_i16(focus_y_mm);
    sp.ch_c = static_cast<uint16_t>(std::clamp(std::lround(acoustic_power_w * 100.0f), 0L, 65535L));
    sp.actuation_gate = sonicate;
    sp.is_positive_margin = true;
    sp.phy_submode = 0x0;
    return sp;
}

RobotCanFdActuatorDriver::RobotCanFdActuatorDriver()
    : MultimodalActuatorDriverBase("RoboticServo_CANFD_Driver", ActuatorPhyId::ROBOT_CANFD, 2000, 0x2)
{
}

ActuatorSetpoint RobotCanFdActuatorDriver::make_velocity_setpoint(
    float vx_mm_s,
    float vy_mm_s,
    float vz_mm_s,
    bool servo_enable) noexcept
{
    // Encode velocity in um/s (clamped to int16 for X/Y, biased uint16 [32768 = 0] for Z)
    const auto vel_i16 = [](float mm_s) -> int16_t {
        const long um_s = std::clamp(std::lround(mm_s * 1000.0f), -32767L, 32767L);
        return static_cast<int16_t>(um_s);
    };
    const long vz_biased = std::clamp(std::lround(vz_mm_s * 1000.0f) + 32768L, 0L, 65535L);

    ActuatorSetpoint sp{};
    sp.ch_a = vel_i16(vx_mm_s);
    sp.ch_b = vel_i16(vy_mm_s);
    sp.ch_c = static_cast<uint16_t>(vz_biased);
    sp.actuation_gate = servo_enable;
    sp.is_positive_margin = true;
    sp.phy_submode = 0x2;
    return sp;
}

PiezoDacActuatorDriver::PiezoDacActuatorDriver()
    : MultimodalActuatorDriverBase("PiezoMicroStage_DAC_Driver", ActuatorPhyId::PIEZO_DAC, 20000, 0x0)
{
}

ActuatorSetpoint PiezoDacActuatorDriver::make_stage_setpoint(
    float x_um,
    float y_um,
    float z_um,
    bool stage_enable) noexcept
{
    ActuatorSetpoint sp{};
    sp.ch_a = static_cast<int16_t>(std::clamp(std::lround(x_um), -32767L, 32767L));
    sp.ch_b = static_cast<int16_t>(std::clamp(std::lround(y_um), -32767L, 32767L));
    sp.ch_c = static_cast<uint16_t>(std::clamp(std::lround(z_um), 0L, 65535L));
    sp.actuation_gate = stage_enable;
    sp.is_positive_margin = true;
    sp.phy_submode = 0x0;
    return sp;
}

IreHvActuatorDriver::IreHvActuatorDriver()
    : MultimodalActuatorDriverBase("CardiacGated_IRE_HV_Driver", ActuatorPhyId::IRE_HV, 1000, 0x0)
{
}

ActuatorSetpoint IreHvActuatorDriver::make_pulse_setpoint(
    uint16_t electrode_pair_mask,
    uint16_t pulse_width_cycles,
    uint16_t voltage_v,
    bool fire_hv_pulse) noexcept
{
    ActuatorSetpoint sp{};
    sp.ch_a = static_cast<int16_t>(electrode_pair_mask);
    sp.ch_b = static_cast<int16_t>(pulse_width_cycles);
    sp.ch_c = std::min<uint16_t>(voltage_v, 3500U); // Cap at 3,500 V hardware rating
    sp.actuation_gate = fire_hv_pulse;
    sp.is_positive_margin = true;
    sp.phy_submode = 0x0;
    return sp;
}

} // namespace SurgicalCore::HAL
