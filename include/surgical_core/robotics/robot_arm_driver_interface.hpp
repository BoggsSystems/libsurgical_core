#pragma once

#include "surgical_core/hal/sensor_driver.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace SurgicalCore::Robotics {

inline constexpr size_t MAX_ROBOT_ARM_DOF = 7;

enum class RobotControlMode : uint8_t {
    HoldPosition  = 0,
    JointPosition = 1,
    JointVelocity = 2,
    JointTorque   = 3,
    CartesianPose = 4
};

enum class RobotOperatingState : uint8_t {
    Disconnected = 0,
    Disabled     = 1,
    Monitoring   = 2,
    Homed        = 3,
    Commanding   = 4,
    Faulted      = 5
};

/**
 * @brief Cache-aligned 6/7-DoF surgical robotic arm telemetry snapshot.
 *
 * `T_base_ee` is row-major 4x4 SE(3) with end-effector translation in millimeters
 * at indices [3], [7], [11].
 */
struct alignas(64) RobotArmState {
    uint64_t hw_timestamp_ns{0};
    uint64_t seq_id{0};
    uint8_t dof{7};
    RobotOperatingState operating_state{RobotOperatingState::Disconnected};
    bool is_ready{false};
    bool is_faulted{false};
    bool reflex_or_estop_active{false};
    std::array<float, MAX_ROBOT_ARM_DOF> q_rad{};
    std::array<float, MAX_ROBOT_ARM_DOF> dq_rad_s{};
    std::array<float, MAX_ROBOT_ARM_DOF> tau_nm{};
    std::array<float, 16> T_base_ee{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    std::array<float, 6> external_wrench_6d{}; // [Fx, Fy, Fz (N), Tx, Ty, Tz (N*m)]
    float tracking_quality{1.0f};
};

/**
 * @brief Cache-aligned 6/7-DoF surgical robotic arm setpoint command.
 *
 * Safety invariant: whenever `safety_gate == false`, every driver MUST immediately
 * command hold-position, zero-velocity, and zero active torque.
 */
struct alignas(64) RobotArmCommand {
    uint64_t command_timestamp_ns{0};
    uint64_t seq_id{0};
    uint8_t dof{7};
    RobotControlMode mode{RobotControlMode::HoldPosition};
    bool safety_gate{false};
    std::array<float, MAX_ROBOT_ARM_DOF> q_target_rad{};
    std::array<float, MAX_ROBOT_ARM_DOF> dq_target_rad_s{};
    std::array<float, MAX_ROBOT_ARM_DOF> tau_ff_nm{};
    std::array<float, 16> T_target_base_ee{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
};

class RobotArmSensorAdapter;

/**
 * @brief Abstract 6/7-DoF surgical robotic arm driver contract (FRI, FCI, dVRK CRTK).
 *
 * Hot-path methods (`poll_state`, `send_command`) MUST be non-blocking and
 * zero-allocation after `connect()`.
 */
class IRobotArmDriver : public std::enable_shared_from_this<IRobotArmDriver> {
public:
    virtual ~IRobotArmDriver() = default;

    [[nodiscard]] virtual std::string driver_name() const = 0;
    [[nodiscard]] virtual uint8_t dof() const noexcept = 0;
    [[nodiscard]] virtual uint32_t nominal_rate_hz() const noexcept = 0;

    virtual bool connect() = 0;
    virtual void disconnect() = 0;
    virtual bool enable_servo() = 0;
    virtual bool quick_stop() = 0;

    [[nodiscard]] virtual bool is_connected() const noexcept = 0;
    [[nodiscard]] virtual bool is_faulted() const noexcept = 0;

    virtual bool poll_state(RobotArmState& out_state) noexcept = 0;
    virtual bool send_command(const RobotArmCommand& cmd) noexcept = 0;

    [[nodiscard]] virtual std::shared_ptr<SurgicalCore::HAL::ISensorDriver> as_sensor_driver(
        SurgicalCore::HAL::SensorModality modality =
            SurgicalCore::HAL::SensorModality::OPTICAL_TRACKER_6D);
};

/**
 * @brief Non-blocking, zero-allocation ISensorDriver view over an IRobotArmDriver.
 *
 * Emits frames only when `seq_id` advances so stalled arms trigger
 * `SensorMultiplexerRing`'s 50 ms staleness watchdog.
 */
class RobotArmSensorAdapter final : public SurgicalCore::HAL::ISensorDriver {
public:
    RobotArmSensorAdapter(
        IRobotArmDriver* arm_raw,
        std::shared_ptr<IRobotArmDriver> arm_owner = nullptr,
        SurgicalCore::HAL::SensorModality modality =
            SurgicalCore::HAL::SensorModality::OPTICAL_TRACKER_6D)
        : arm_raw_(arm_raw)
        , arm_owner_(std::move(arm_owner))
        , modality_(modality) {}

    [[nodiscard]] std::string driver_name() const override {
        return arm_raw_ ? (arm_raw_->driver_name() + " [SensorView]") : "RobotArmSensorAdapter(null)";
    }

    [[nodiscard]] SurgicalCore::HAL::SensorModality modality() const noexcept override {
        return modality_;
    }

    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override {
        return arm_raw_ ? arm_raw_->nominal_rate_hz() : 0U;
    }

    [[nodiscard]] bool is_volumetric() const noexcept override { return false; }

    bool start() override {
        last_seq_id_ = 0;
        has_prev_pos_ = false;
        return arm_raw_ != nullptr && (arm_raw_->is_connected() || arm_raw_->connect());
    }

    void stop() override {
        last_seq_id_ = 0;
        has_prev_pos_ = false;
    }

    [[nodiscard]] bool is_running() const noexcept override {
        return arm_raw_ != nullptr && arm_raw_->is_connected();
    }

    bool poll_next_frame(SurgicalCore::HAL::SensorFrameHeader& out_frame) override {
        if (!arm_raw_ || !arm_raw_->is_connected()) {
            return false;
        }
        RobotArmState st{};
        if (!arm_raw_->poll_state(st)) {
            return false;
        }
        if (st.seq_id == 0ULL || st.seq_id == last_seq_id_) {
            return false;
        }
        last_seq_id_ = st.seq_id;

        out_frame = SurgicalCore::HAL::SensorFrameHeader{};
        out_frame.hw_timestamp_ns = st.hw_timestamp_ns;
        out_frame.frame_seq = st.seq_id;
        out_frame.modality = modality_;
        out_frame.dtype_code = static_cast<uint8_t>(SurgicalCore::HAL::SensorDType::FLOAT32);
        out_frame.ecg_rwave_in_window = true;
        std::copy(st.T_base_ee.begin(), st.T_base_ee.end(), out_frame.T_sensor_to_world);

        const float px = st.T_base_ee[3];
        const float py = st.T_base_ee[7];
        const float pz = st.T_base_ee[11];
        if (has_prev_pos_) {
            out_frame.pose_delta_um[0] = (px - prev_pos_mm_[0]) * 1000.0f;
            out_frame.pose_delta_um[1] = (py - prev_pos_mm_[1]) * 1000.0f;
            out_frame.pose_delta_um[2] = (pz - prev_pos_mm_[2]) * 1000.0f;
        }
        prev_pos_mm_ = {px, py, pz};
        has_prev_pos_ = true;

        const float fx = st.external_wrench_6d[0];
        const float fy = st.external_wrench_6d[1];
        const float fz = st.external_wrench_6d[2];
        out_frame.force_newtons = std::sqrt(fx * fx + fy * fy + fz * fz);
        out_frame.confidence = (st.is_faulted || !st.is_ready || st.reflex_or_estop_active)
            ? 0.0f
            : st.tracking_quality;
        return true;
    }

private:
    IRobotArmDriver* arm_raw_{nullptr};
    std::shared_ptr<IRobotArmDriver> arm_owner_{};
    SurgicalCore::HAL::SensorModality modality_{
        SurgicalCore::HAL::SensorModality::OPTICAL_TRACKER_6D};
    uint64_t last_seq_id_{0};
    std::array<float, 3> prev_pos_mm_{0.0f, 0.0f, 0.0f};
    bool has_prev_pos_{false};
};

inline std::shared_ptr<SurgicalCore::HAL::ISensorDriver> IRobotArmDriver::as_sensor_driver(
    SurgicalCore::HAL::SensorModality modality)
{
    std::shared_ptr<IRobotArmDriver> owner;
    try {
        owner = weak_from_this().lock();
    } catch (...) {
        owner.reset();
    }
    return std::make_shared<RobotArmSensorAdapter>(this, std::move(owner), modality);
}

} // namespace SurgicalCore::Robotics
