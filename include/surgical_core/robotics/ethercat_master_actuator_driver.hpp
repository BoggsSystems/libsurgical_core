#pragma once

#include "surgical_core/hal/actuator_driver.hpp"
#include "surgical_core/robotics/ethercat_types.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace SurgicalCore::Robotics {

/// Deterministic in-memory Layer-2 EtherCAT loopback transport for macOS/Linux verification.
class LoopbackEtherCatTransport final : public IEtherCatLayer2Transport {
public:
    using FrameHandler = std::function<bool(const std::vector<uint8_t>& tx, std::vector<uint8_t>& rx)>;

    explicit LoopbackEtherCatTransport(FrameHandler handler = nullptr);

    void set_handler(FrameHandler handler);
    bool open(const std::string& interface_name) override;
    void close() override;
    [[nodiscard]] bool is_open() const noexcept override { return open_; }
    bool send_and_receive(
        const std::vector<uint8_t>& tx_frame,
        std::vector<uint8_t>& rx_frame,
        uint32_t timeout_us) override;

private:
    bool open_{false};
    std::string ifname_;
    FrameHandler handler_;
};

#ifdef __linux__
/// Raw Linux AF_PACKET Layer-2 EtherCAT (0x88A4) socket transport for SC-200 100BASE-TX/1000BASE-T MAC/PHY.
/// IRON-BIRD-VERIFY: requires physical Orin NX + EtherCAT servo chain with CAP_NET_RAW.
class LinuxAfPacketEtherCatTransport final : public IEtherCatLayer2Transport {
public:
    LinuxAfPacketEtherCatTransport() = default;
    ~LinuxAfPacketEtherCatTransport() override;

    bool open(const std::string& interface_name) override;
    void close() override;
    [[nodiscard]] bool is_open() const noexcept override { return sock_fd_ >= 0; }
    bool send_and_receive(
        const std::vector<uint8_t>& tx_frame,
        std::vector<uint8_t>& rx_frame,
        uint32_t timeout_us) override;

private:
    int sock_fd_{-1};
    int ifindex_{0};
    std::array<uint8_t, 6> src_mac_{};
};
#endif

/// Standard 100BASE-TX/1000BASE-T raw Layer-2 (0x88A4) EtherCAT Master implementing
/// SurgicalCore::HAL::IActuatorDriver and 6-axis CiA 402 CSP/CST cyclic PDO exchange.
class EtherCatMasterActuatorDriver final : public SurgicalCore::HAL::IActuatorDriver {
public:
    EtherCatMasterActuatorDriver(
        std::shared_ptr<IEtherCatLayer2Transport> transport,
        std::shared_ptr<IDistributedClockSync> dc_sync = std::make_shared<PiDistributedClockSync>(),
        uint16_t slave_station_addr = 0x1001U,
        uint32_t pacer_hz = 2000U);

    ~EtherCatMasterActuatorDriver() override = default;

    // SurgicalCore::HAL::IActuatorDriver interface
    [[nodiscard]] std::string driver_name() const override;
    [[nodiscard]] SurgicalCore::HAL::ActuatorPhyId phy_id() const noexcept override {
        return SurgicalCore::HAL::ActuatorPhyId::ROBOT_CANFD;
    }
    [[nodiscard]] uint32_t default_pacer_hz() const noexcept override { return pacer_hz_; }
    [[nodiscard]] SurgicalCore::HAL::PackedActuatorFrame pack_setpoint(
        const SurgicalCore::HAL::ActuatorSetpoint& setpoint) override;
    bool push_to_fpga(
        SurgicalCore::HAL::IFPGABus& fpga,
        const SurgicalCore::HAL::ActuatorSetpoint& setpoint) override;

    // EtherCAT Master & CiA 402 Lifecycle
    bool initialize_bus(const std::string& interface_name = "eth0");
    bool enable_operation(
        Cia402ModeOfOperation mode,
        const std::array<int32_t, NUM_ROBOT_AXES>& initial_positions = {});
    bool quick_stop();
    bool fault_reset();

    bool cyclic_exchange(
        const std::array<AxisCommand, NUM_ROBOT_AXES>& commands,
        std::array<AxisFeedback, NUM_ROBOT_AXES>& out_feedback,
        uint64_t master_time_ns);

    void set_expected_pdo_wkc(uint16_t wkc) noexcept { expected_pdo_wkc_ = wkc; }
    [[nodiscard]] uint16_t expected_pdo_wkc() const noexcept { return expected_pdo_wkc_; }
    [[nodiscard]] uint16_t last_pdo_wkc() const noexcept { return last_pdo_wkc_; }
    [[nodiscard]] bool is_bus_initialized() const noexcept { return bus_initialized_; }
    [[nodiscard]] bool is_faulted() const noexcept { return faulted_; }
    [[nodiscard]] std::string fault_reason() const { return fault_reason_; }
    [[nodiscard]] int64_t dc_phase_error_ns() const noexcept;
    [[nodiscard]] int64_t dc_compensated_cycle_ns() const noexcept;
    [[nodiscard]] uint64_t cyclic_frames_exchanged() const noexcept { return cyclic_frames_; }
    [[nodiscard]] const std::array<AxisFeedback, NUM_ROBOT_AXES>& last_feedback() const noexcept {
        return last_feedback_;
    }

private:
    bool send_control_step(
        uint16_t controlword,
        Cia402ModeOfOperation mode,
        const std::array<int32_t, NUM_ROBOT_AXES>& hold_positions,
        uint64_t master_time_ns);

    std::shared_ptr<IEtherCatLayer2Transport> transport_;
    std::shared_ptr<IDistributedClockSync> dc_sync_;
    uint16_t slave_station_addr_{0x1001U};
    uint32_t pacer_hz_{2000U};
    uint16_t expected_pdo_wkc_{3U};
    uint16_t last_pdo_wkc_{0U};
    uint8_t next_idx_{1U};
    bool bus_initialized_{false};
    bool faulted_{false};
    std::string fault_reason_;
    uint64_t cyclic_frames_{0U};
    std::atomic<uint8_t> rolling_fpga_seq_{0U};
    std::array<AxisFeedback, NUM_ROBOT_AXES> last_feedback_{};
};

} // namespace SurgicalCore::Robotics
