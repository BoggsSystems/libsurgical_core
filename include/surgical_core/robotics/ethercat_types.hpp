#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace SurgicalCore::Robotics {

inline constexpr uint16_t ETHERCAT_ETHERTYPE = 0x88A4U;
inline constexpr uint16_t ETHERCAT_DC_REG_SYS_TIME = 0x0910U;
inline constexpr uint16_t ETHERCAT_DC_REG_SYNC0_CYCLE = 0x09A0U;
inline constexpr uint16_t ETHERCAT_REG_STATION_ADDR = 0x0010U;
inline constexpr uint16_t ETHERCAT_REG_AL_STATUS = 0x0130U;

enum class EtherCatCommand : uint8_t {
    NOP  = 0x00,
    APRD = 0x01,
    APWR = 0x02,
    FPRD = 0x04,
    FPWR = 0x05,
    BRD  = 0x07,
    BWR  = 0x08,
    LRD  = 0x0A,
    LWR  = 0x0B,
    LRW  = 0x0C
};

struct EtherCatDatagram {
    EtherCatCommand cmd{EtherCatCommand::NOP};
    uint8_t idx{0};
    uint32_t addr{0};
    uint16_t irq{0};
    std::vector<uint8_t> data;
    uint16_t wkc{0};

    [[nodiscard]] static constexpr uint32_t pack_phys_addr(uint16_t adp, uint16_t ado) noexcept {
        return static_cast<uint32_t>(adp) | (static_cast<uint32_t>(ado) << 16);
    }
    [[nodiscard]] static constexpr uint16_t adp(uint32_t addr) noexcept {
        return static_cast<uint16_t>(addr & 0xFFFFU);
    }
    [[nodiscard]] static constexpr uint16_t ado(uint32_t addr) noexcept {
        return static_cast<uint16_t>((addr >> 16) & 0xFFFFU);
    }
};

struct EtherCatFrame {
    std::array<uint8_t, 6> dst_mac{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    std::array<uint8_t, 6> src_mac{0x02, 0x53, 0x43, 0x32, 0x30, 0x30};
    std::vector<EtherCatDatagram> datagrams;
};

class EtherCatFrameCodec {
public:
    [[nodiscard]] static std::vector<uint8_t> encode(const EtherCatFrame& frame);
    [[nodiscard]] static bool decode(const std::vector<uint8_t>& raw, EtherCatFrame& out_frame);
};

// =============================================================================
// CiA 402 Servo Drive Profile (CSP 0x08 / CST 0x0A)
// =============================================================================

enum class Cia402State : uint8_t {
    NotReadyToSwitchOn = 0,
    SwitchOnDisabled   = 1,
    ReadyToSwitchOn    = 2,
    SwitchedOn         = 3,
    OperationEnabled   = 4,
    QuickStopActive    = 5,
    FaultReactionActive= 6,
    Fault              = 7
};

enum class Cia402ModeOfOperation : int8_t {
    NoMode                    = 0,
    ProfilePosition           = 1,
    CyclicSynchronousPosition = 8,  // 0x08 CSP
    CyclicSynchronousVelocity = 9,  // 0x09 CSV
    CyclicSynchronousTorque   = 10  // 0x0A CST
};

namespace Cia402Controlword {
    inline constexpr uint16_t DisableVoltage  = 0x0000U;
    inline constexpr uint16_t QuickStop       = 0x0002U;
    inline constexpr uint16_t Shutdown        = 0x0006U;
    inline constexpr uint16_t SwitchOn        = 0x0007U;
    inline constexpr uint16_t EnableOperation = 0x000FU;
    inline constexpr uint16_t FaultReset      = 0x0080U;
} // namespace Cia402Controlword

namespace Cia402StatuswordBits {
    inline constexpr uint16_t ReadyToSwitchOn  = 0x0001U;
    inline constexpr uint16_t SwitchedOn       = 0x0002U;
    inline constexpr uint16_t OperationEnabled = 0x0004U;
    inline constexpr uint16_t Fault            = 0x0008U;
    inline constexpr uint16_t VoltageEnabled   = 0x0010U;
    inline constexpr uint16_t QuickStopInactive= 0x0020U; // 1 = not in quick stop, 0 = quick stop active
    inline constexpr uint16_t SwitchOnDisabled = 0x0040U;
    inline constexpr uint16_t Warning          = 0x0080U;
    inline constexpr uint16_t TargetReached    = 0x0400U;
    inline constexpr uint16_t FollowingError   = 0x2000U;
} // namespace Cia402StatuswordBits

[[nodiscard]] constexpr Cia402State decode_cia402_state(uint16_t sw) noexcept {
    if ((sw & 0x004FU) == 0x0000U) return Cia402State::NotReadyToSwitchOn;
    if ((sw & 0x004FU) == 0x0040U) return Cia402State::SwitchOnDisabled;
    if ((sw & 0x006FU) == 0x0021U) return Cia402State::ReadyToSwitchOn;
    if ((sw & 0x006FU) == 0x0023U) return Cia402State::SwitchedOn;
    if ((sw & 0x006FU) == 0x0027U) return Cia402State::OperationEnabled;
    if ((sw & 0x006FU) == 0x0007U) return Cia402State::QuickStopActive;
    if ((sw & 0x004FU) == 0x000FU) return Cia402State::FaultReactionActive;
    if ((sw & 0x004FU) == 0x0008U) return Cia402State::Fault;
    return Cia402State::NotReadyToSwitchOn;
}

inline constexpr size_t NUM_ROBOT_AXES = 6;
inline constexpr size_t AXIS_PDO_BYTES = 12;
inline constexpr size_t TOTAL_PDO_BYTES = NUM_ROBOT_AXES * AXIS_PDO_BYTES; // 72 bytes

struct AxisCommand {
    uint16_t controlword{Cia402Controlword::DisableVoltage};
    Cia402ModeOfOperation mode{Cia402ModeOfOperation::CyclicSynchronousPosition};
    int32_t target_position_counts{0};
    int16_t target_torque_per_thousand{0};
    int16_t torque_offset_per_thousand{0};
};

struct AxisFeedback {
    uint16_t statusword{0};
    Cia402State state{Cia402State::NotReadyToSwitchOn};
    Cia402ModeOfOperation mode_display{Cia402ModeOfOperation::NoMode};
    uint8_t error_flags{0};
    int32_t actual_position_counts{0};
    int16_t actual_torque_per_thousand{0};
    int16_t following_error_counts{0};
};

void pack_axis_rx_pdo(const std::array<AxisCommand, NUM_ROBOT_AXES>& cmds, uint8_t* dst_72b) noexcept;
void unpack_axis_rx_pdo(const uint8_t* src_72b, std::array<AxisCommand, NUM_ROBOT_AXES>& cmds) noexcept;
void pack_axis_tx_pdo(const std::array<AxisFeedback, NUM_ROBOT_AXES>& fb, uint8_t* dst_72b) noexcept;
void unpack_axis_tx_pdo(const uint8_t* src_72b, std::array<AxisFeedback, NUM_ROBOT_AXES>& fb) noexcept;

// =============================================================================
// Layer-2 Transport & Distributed Clocks (DC SYNC0) Abstractions
// =============================================================================

class IEtherCatLayer2Transport {
public:
    virtual ~IEtherCatLayer2Transport() = default;
    virtual bool open(const std::string& interface_name) = 0;
    virtual void close() = 0;
    [[nodiscard]] virtual bool is_open() const noexcept = 0;
    virtual bool send_and_receive(
        const std::vector<uint8_t>& tx_frame,
        std::vector<uint8_t>& rx_frame,
        uint32_t timeout_us) = 0;
};

class IDistributedClockSync {
public:
    virtual ~IDistributedClockSync() = default;
    virtual void configure(uint32_t sync0_cycle_ns, int64_t shift_time_ns = 0) = 0;
    virtual void record_reference_clock_sample(uint64_t master_time_ns, uint64_t slave_dc_time_ns) = 0;
    [[nodiscard]] virtual int64_t compute_phase_error_ns() const noexcept = 0;
    [[nodiscard]] virtual int64_t compute_compensated_cycle_ns() const noexcept = 0;
    [[nodiscard]] virtual uint64_t next_sync0_deadline_ns(uint64_t now_ns) const noexcept = 0;
};

class PiDistributedClockSync final : public IDistributedClockSync {
public:
    explicit PiDistributedClockSync(double kp = 0.25, double ki = 0.05) noexcept;

    void configure(uint32_t sync0_cycle_ns, int64_t shift_time_ns = 0) override;
    void record_reference_clock_sample(uint64_t master_time_ns, uint64_t slave_dc_time_ns) override;
    [[nodiscard]] int64_t compute_phase_error_ns() const noexcept override { return last_phase_error_ns_; }
    [[nodiscard]] int64_t compute_compensated_cycle_ns() const noexcept override { return compensated_cycle_ns_; }
    [[nodiscard]] uint64_t next_sync0_deadline_ns(uint64_t now_ns) const noexcept override;
    [[nodiscard]] int64_t estimated_offset_ns() const noexcept { return offset_ns_; }

private:
    double kp_{0.25};
    double ki_{0.05};
    uint32_t nominal_cycle_ns_{500000U}; // 2 kHz default
    int64_t shift_time_ns_{0};
    bool has_lock_{false};
    int64_t offset_ns_{0};
    int64_t last_phase_error_ns_{0};
    double integral_err_ns_{0.0};
    int64_t compensated_cycle_ns_{500000};
};

} // namespace SurgicalCore::Robotics
