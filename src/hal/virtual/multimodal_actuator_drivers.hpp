#pragma once

#include "actuator_driver_interface.hpp"
#include <atomic>
#include <cstdint>
#include <string>

namespace SurgicalCore::HAL {

class MultimodalActuatorDriverBase : public IActuatorDriver {
public:
    MultimodalActuatorDriverBase(
        std::string name,
        ActuatorPhyId phy,
        uint32_t pacer_hz,
        uint8_t default_submode = 0);

    ~MultimodalActuatorDriverBase() override = default;

    [[nodiscard]] std::string driver_name() const override { return name_; }
    [[nodiscard]] ActuatorPhyId phy_id() const noexcept override { return phy_; }
    [[nodiscard]] uint32_t default_pacer_hz() const noexcept override { return pacer_hz_; }

    [[nodiscard]] PackedActuatorFrame pack_setpoint(const ActuatorSetpoint& setpoint) override;
    bool push_to_fpga(IFPGABus& fpga, const ActuatorSetpoint& setpoint) override;

    /// Programs FPGA BAR0 pacer period (at 100 MHz default) and enables hardware parity + PHY bit.
    void configure_fpga_channel(IFPGABus& fpga,
                                bool enable_parity_check = true,
                                uint32_t sys_clk_hz = 100'000'000U) const;

    [[nodiscard]] uint64_t frames_pushed() const noexcept {
        return frames_pushed_.load(std::memory_order_relaxed);
    }

private:
    std::string           name_;
    ActuatorPhyId         phy_;
    uint32_t              pacer_hz_;
    uint8_t               default_submode_;
    std::atomic<uint8_t>  rolling_seq_{0};
    std::atomic<uint64_t> frames_pushed_{0};
};

/// PHY 0: XY2-100 Differential Galvanometer + 1030 nm Femtosecond Laser AOM Driver (20 kHz)
class Xy2GalvoActuatorDriver final : public MultimodalActuatorDriverBase {
public:
    Xy2GalvoActuatorDriver();

    [[nodiscard]] static ActuatorSetpoint make_optical_setpoint(
        float x_um,
        float y_um,
        float energy_uj,
        bool fire_gate,
        float field_half_span_um = 10000.0f) noexcept;
};

/// PHY 1: Phased-Array HIFU SPI Beamformer + RF Gate/Crowbar Driver (10 kHz)
class HifuSpiActuatorDriver final : public MultimodalActuatorDriverBase {
public:
    HifuSpiActuatorDriver();

    [[nodiscard]] static ActuatorSetpoint make_focal_setpoint(
        float focus_x_mm,
        float focus_y_mm,
        float acoustic_power_w,
        bool sonicate) noexcept;
};

/// PHY 2: Robotic Servo CAN-FD Torque/Velocity + 24V Fail-Safe Brake Driver (2 kHz)
class RobotCanFdActuatorDriver final : public MultimodalActuatorDriverBase {
public:
    RobotCanFdActuatorDriver();

    [[nodiscard]] static ActuatorSetpoint make_velocity_setpoint(
        float vx_mm_s,
        float vy_mm_s,
        float vz_mm_s,
        bool servo_enable) noexcept;
};

/// PHY 3: 3-Axis Piezo Micro-Stage DAC Driver (20 kHz)
class PiezoDacActuatorDriver final : public MultimodalActuatorDriverBase {
public:
    PiezoDacActuatorDriver();

    [[nodiscard]] static ActuatorSetpoint make_stage_setpoint(
        float x_um,
        float y_um,
        float z_um,
        bool stage_enable) noexcept;
};

/// PHY 4: Cardiac ECG R-Wave Synchronized IRE High-Voltage Pulsed-Field Driver (1 kHz)
class IreHvActuatorDriver final : public MultimodalActuatorDriverBase {
public:
    IreHvActuatorDriver();

    [[nodiscard]] static ActuatorSetpoint make_pulse_setpoint(
        uint16_t electrode_pair_mask,
        uint16_t pulse_width_cycles,
        uint16_t voltage_v,
        bool fire_hv_pulse) noexcept;
};

} // namespace SurgicalCore::HAL
