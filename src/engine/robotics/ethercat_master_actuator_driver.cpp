#include "surgical_core/robotics/ethercat_master_actuator_driver.hpp"

#include <algorithm>
#include <cstring>

#ifdef __linux__
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace SurgicalCore::Robotics {

// =============================================================================
// LoopbackEtherCatTransport
// =============================================================================

LoopbackEtherCatTransport::LoopbackEtherCatTransport(FrameHandler handler)
    : handler_(std::move(handler)) {}

void LoopbackEtherCatTransport::set_handler(FrameHandler handler) {
    handler_ = std::move(handler);
}

bool LoopbackEtherCatTransport::open(const std::string& interface_name) {
    ifname_ = interface_name;
    open_ = static_cast<bool>(handler_);
    return open_;
}

void LoopbackEtherCatTransport::close() {
    open_ = false;
}

bool LoopbackEtherCatTransport::send_and_receive(
    const std::vector<uint8_t>& tx_frame,
    std::vector<uint8_t>& rx_frame,
    uint32_t timeout_us)
{
    (void)timeout_us;
    if (!open_ || !handler_) {
        return false;
    }
    return handler_(tx_frame, rx_frame);
}

// =============================================================================
// LinuxAfPacketEtherCatTransport (#ifdef __linux__)
// =============================================================================
#ifdef __linux__
LinuxAfPacketEtherCatTransport::~LinuxAfPacketEtherCatTransport() {
    close();
}

bool LinuxAfPacketEtherCatTransport::open(const std::string& interface_name) {
    close();
    sock_fd_ = ::socket(AF_PACKET, SOCK_RAW, htons(ETHERCAT_ETHERTYPE));
    if (sock_fd_ < 0) {
        return false;
    }

    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
    if (::ioctl(sock_fd_, SIOCGIFINDEX, &ifr) < 0) {
        close();
        return false;
    }
    ifindex_ = ifr.ifr_ifindex;

    if (::ioctl(sock_fd_, SIOCGIFHWADDR, &ifr) == 0) {
        std::memcpy(src_mac_.data(), ifr.ifr_hwaddr.sa_data, 6);
    }

    struct sockaddr_ll sll {};
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(ETHERCAT_ETHERTYPE);
    sll.sll_ifindex = ifindex_;
    if (::bind(sock_fd_, reinterpret_cast<struct sockaddr*>(&sll), sizeof(sll)) < 0) {
        close();
        return false;
    }
    return true;
}

void LinuxAfPacketEtherCatTransport::close() {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    ifindex_ = 0;
}

bool LinuxAfPacketEtherCatTransport::send_and_receive(
    const std::vector<uint8_t>& tx_frame,
    std::vector<uint8_t>& rx_frame,
    uint32_t timeout_us)
{
    if (sock_fd_ < 0 || tx_frame.size() < 14) {
        return false;
    }
    struct sockaddr_ll sll {};
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(ETHERCAT_ETHERTYPE);
    sll.sll_ifindex = ifindex_;
    sll.sll_halen = 6;
    std::memcpy(sll.sll_addr, tx_frame.data(), 6);

    const ssize_t sent = ::sendto(
        sock_fd_, tx_frame.data(), tx_frame.size(), 0,
        reinterpret_cast<const struct sockaddr*>(&sll), sizeof(sll));
    if (sent != static_cast<ssize_t>(tx_frame.size())) {
        return false;
    }

    struct pollfd pfd {};
    pfd.fd = sock_fd_;
    pfd.events = POLLIN;
    const int timeout_ms = std::max(1, static_cast<int>((timeout_us + 999U) / 1000U));
    if (::poll(&pfd, 1, timeout_ms) <= 0) {
        return false;
    }

    rx_frame.resize(1518);
    const ssize_t n = ::recvfrom(sock_fd_, rx_frame.data(), rx_frame.size(), 0, nullptr, nullptr);
    if (n <= 0) {
        rx_frame.clear();
        return false;
    }
    rx_frame.resize(static_cast<size_t>(n));
    return true;
}
#endif

// =============================================================================
// EtherCatMasterActuatorDriver
// =============================================================================

EtherCatMasterActuatorDriver::EtherCatMasterActuatorDriver(
    std::shared_ptr<IEtherCatLayer2Transport> transport,
    std::shared_ptr<IDistributedClockSync> dc_sync,
    uint16_t slave_station_addr,
    uint32_t pacer_hz)
    : transport_(std::move(transport))
    , dc_sync_(std::move(dc_sync))
    , slave_station_addr_(slave_station_addr)
    , pacer_hz_(pacer_hz == 0U ? 2000U : pacer_hz)
{
    if (dc_sync_) {
        dc_sync_->configure(1'000'000'000U / pacer_hz_, 0);
    }
}

std::string EtherCatMasterActuatorDriver::driver_name() const {
    return "EtherCatMasterActuatorDriver (100BASE-TX/1000BASE-T Layer-2 0x88A4 CiA 402)";
}

SurgicalCore::HAL::PackedActuatorFrame EtherCatMasterActuatorDriver::pack_setpoint(
    const SurgicalCore::HAL::ActuatorSetpoint& setpoint)
{
    const uint8_t seq = rolling_fpga_seq_.fetch_add(1U, std::memory_order_relaxed) & 0x3FU;
    SurgicalCore::HAL::ActuatorSetpoint gated = setpoint;
    if (faulted_) {
        gated.actuation_gate = false;
    }
    return SurgicalCore::HAL::ActuatorFramePacker::pack_setpoint(phy_id(), seq, gated);
}

bool EtherCatMasterActuatorDriver::push_to_fpga(
    SurgicalCore::HAL::IFPGABus& fpga,
    const SurgicalCore::HAL::ActuatorSetpoint& setpoint)
{
    const auto frame = pack_setpoint(setpoint);
    fpga.write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_LO, frame.lo());
    fpga.write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_HI, frame.hi());
    return !faulted_;
}

bool EtherCatMasterActuatorDriver::initialize_bus(const std::string& interface_name) {
    if (!transport_) {
        faulted_ = true;
        fault_reason_ = "No Layer-2 EtherCAT transport configured";
        return false;
    }
    if (!transport_->is_open() && !transport_->open(interface_name)) {
        faulted_ = true;
        fault_reason_ = "Failed to open Layer-2 EtherCAT interface " + interface_name;
        return false;
    }

    // 1. APRD slave discovery + FPWR station address assignment + DC SYNC0 cycle config
    EtherCatFrame init_frame;
    EtherCatDatagram aprd;
    aprd.cmd = EtherCatCommand::APRD;
    aprd.idx = next_idx_++;
    aprd.addr = EtherCatDatagram::pack_phys_addr(0x0000U, ETHERCAT_REG_AL_STATUS);
    aprd.data.assign(2, 0x00U);

    EtherCatDatagram fpwr_addr;
    fpwr_addr.cmd = EtherCatCommand::FPWR;
    fpwr_addr.idx = next_idx_++;
    fpwr_addr.addr = EtherCatDatagram::pack_phys_addr(0x0000U, ETHERCAT_REG_STATION_ADDR);
    fpwr_addr.data = {
        static_cast<uint8_t>(slave_station_addr_ & 0xFFU),
        static_cast<uint8_t>((slave_station_addr_ >> 8) & 0xFFU)
    };

    const uint32_t cycle_ns = 1'000'000'000U / pacer_hz_;
    EtherCatDatagram fpwr_dc;
    fpwr_dc.cmd = EtherCatCommand::FPWR;
    fpwr_dc.idx = next_idx_++;
    fpwr_dc.addr = EtherCatDatagram::pack_phys_addr(slave_station_addr_, ETHERCAT_DC_REG_SYNC0_CYCLE);
    fpwr_dc.data = {
        static_cast<uint8_t>(cycle_ns & 0xFFU),
        static_cast<uint8_t>((cycle_ns >> 8) & 0xFFU),
        static_cast<uint8_t>((cycle_ns >> 16) & 0xFFU),
        static_cast<uint8_t>((cycle_ns >> 24) & 0xFFU)
    };

    init_frame.datagrams = {aprd, fpwr_addr, fpwr_dc};

    std::vector<uint8_t> rx_raw;
    if (!transport_->send_and_receive(EtherCatFrameCodec::encode(init_frame), rx_raw, 2000U)) {
        faulted_ = true;
        fault_reason_ = "EtherCAT bus initialization frame timed out";
        return false;
    }

    EtherCatFrame rx_frame;
    if (!EtherCatFrameCodec::decode(rx_raw, rx_frame) || rx_frame.datagrams.size() < 3) {
        faulted_ = true;
        fault_reason_ = "Malformed EtherCAT initialization response";
        return false;
    }

    for (const auto& dg : rx_frame.datagrams) {
        if (dg.wkc < 1U) {
            faulted_ = true;
            fault_reason_ = "EtherCAT initialization WKC mismatch (no slave responded)";
            return false;
        }
    }

    if (dc_sync_) {
        dc_sync_->configure(cycle_ns, 0);
    }
    bus_initialized_ = true;
    faulted_ = false;
    fault_reason_.clear();
    return true;
}

bool EtherCatMasterActuatorDriver::send_control_step(
    uint16_t controlword,
    Cia402ModeOfOperation mode,
    const std::array<int32_t, NUM_ROBOT_AXES>& hold_positions,
    uint64_t master_time_ns)
{
    std::array<AxisCommand, NUM_ROBOT_AXES> cmds{};
    for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
        cmds[i].controlword = controlword;
        cmds[i].mode = mode;
        cmds[i].target_position_counts = hold_positions[i];
        cmds[i].target_torque_per_thousand = 0;
        cmds[i].torque_offset_per_thousand = 0;
    }
    std::array<AxisFeedback, NUM_ROBOT_AXES> fb{};
    return cyclic_exchange(cmds, fb, master_time_ns);
}

bool EtherCatMasterActuatorDriver::enable_operation(
    Cia402ModeOfOperation mode,
    const std::array<int32_t, NUM_ROBOT_AXES>& initial_positions)
{
    if (!bus_initialized_ && !initialize_bus()) {
        return false;
    }

    const uint64_t dt_ns = 1'000'000'000ULL / pacer_hz_;
    uint64_t t_ns = (cyclic_frames_ + 1ULL) * dt_ns;

    // CiA 402 state machine sequence: Shutdown (0x0006) -> Switch On (0x0007) -> Enable Operation (0x000F)
    if (!send_control_step(Cia402Controlword::Shutdown, mode, initial_positions, t_ns)) {
        return false;
    }
    t_ns += dt_ns;
    if (!send_control_step(Cia402Controlword::SwitchOn, mode, initial_positions, t_ns)) {
        return false;
    }
    t_ns += dt_ns;
    if (!send_control_step(Cia402Controlword::EnableOperation, mode, initial_positions, t_ns)) {
        return false;
    }

    for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
        if (last_feedback_[i].state != Cia402State::OperationEnabled) {
            faulted_ = true;
            fault_reason_ = "Axis failed to reach CiA 402 OperationEnabled state";
            return false;
        }
    }
    return true;
}

bool EtherCatMasterActuatorDriver::quick_stop() {
    std::array<int32_t, NUM_ROBOT_AXES> hold{};
    for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
        hold[i] = last_feedback_[i].actual_position_counts;
    }
    const uint64_t t_ns = (cyclic_frames_ + 1ULL) * (1'000'000'000ULL / pacer_hz_);
    return send_control_step(
        Cia402Controlword::QuickStop,
        Cia402ModeOfOperation::CyclicSynchronousPosition,
        hold,
        t_ns);
}

bool EtherCatMasterActuatorDriver::fault_reset() {
    std::array<int32_t, NUM_ROBOT_AXES> hold{};
    for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
        hold[i] = last_feedback_[i].actual_position_counts;
    }
    faulted_ = false;
    fault_reason_.clear();
    const uint64_t t_ns = (cyclic_frames_ + 1ULL) * (1'000'000'000ULL / pacer_hz_);
    return send_control_step(
        Cia402Controlword::FaultReset,
        Cia402ModeOfOperation::CyclicSynchronousPosition,
        hold,
        t_ns);
}

bool EtherCatMasterActuatorDriver::cyclic_exchange(
    const std::array<AxisCommand, NUM_ROBOT_AXES>& commands,
    std::array<AxisFeedback, NUM_ROBOT_AXES>& out_feedback,
    uint64_t master_time_ns)
{
    if (!transport_ || !transport_->is_open()) {
        faulted_ = true;
        fault_reason_ = "EtherCAT Layer-2 transport is not open";
        return false;
    }

    EtherCatFrame tx_frame;
    EtherCatDatagram lrw;
    lrw.cmd = EtherCatCommand::LRW;
    lrw.idx = next_idx_++;
    lrw.addr = 0x00010000U;
    lrw.data.resize(TOTAL_PDO_BYTES, 0x00U);
    pack_axis_rx_pdo(commands, lrw.data.data());

    EtherCatDatagram fprd_dc;
    fprd_dc.cmd = EtherCatCommand::FPRD;
    fprd_dc.idx = next_idx_++;
    fprd_dc.addr = EtherCatDatagram::pack_phys_addr(slave_station_addr_, ETHERCAT_DC_REG_SYS_TIME);
    fprd_dc.data.assign(8, 0x00U);

    tx_frame.datagrams = {lrw, fprd_dc};

    std::vector<uint8_t> rx_raw;
    if (!transport_->send_and_receive(EtherCatFrameCodec::encode(tx_frame), rx_raw, 1000U)) {
        faulted_ = true;
        fault_reason_ = "EtherCAT cyclic LRW exchange failed / timed out";
        return false;
    }

    EtherCatFrame rx_frame;
    if (!EtherCatFrameCodec::decode(rx_raw, rx_frame) || rx_frame.datagrams.size() < 2) {
        faulted_ = true;
        fault_reason_ = "Malformed EtherCAT cyclic response frame";
        return false;
    }

    const auto& pdo_dg = rx_frame.datagrams[0];
    const auto& dc_dg = rx_frame.datagrams[1];
    last_pdo_wkc_ = pdo_dg.wkc;

    if (pdo_dg.wkc != expected_pdo_wkc_) {
        faulted_ = true;
        fault_reason_ = "EtherCAT WKC mismatch: expected " + std::to_string(expected_pdo_wkc_) +
                        ", got " + std::to_string(pdo_dg.wkc);
        return false;
    }
    if (pdo_dg.data.size() < TOTAL_PDO_BYTES) {
        faulted_ = true;
        fault_reason_ = "EtherCAT LRW payload shorter than 72 bytes";
        return false;
    }

    unpack_axis_tx_pdo(pdo_dg.data.data(), out_feedback);
    last_feedback_ = out_feedback;
    ++cyclic_frames_;

    // Feed DC SYNC0 reference clock sample
    if (dc_sync_ && dc_dg.wkc >= 1U && dc_dg.data.size() >= 8) {
        uint64_t slave_dc_ns = 0;
        for (size_t b = 0; b < 8; ++b) {
            slave_dc_ns |= (static_cast<uint64_t>(dc_dg.data[b]) << (b * 8U));
        }
        dc_sync_->record_reference_clock_sample(master_time_ns, slave_dc_ns);
    }

    // Check CiA 402 Fault bit on all 6 axes (unless caller is executing FaultReset)
    const bool resetting = (commands[0].controlword & Cia402Controlword::FaultReset) != 0U;
    if (!resetting) {
        for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
            if ((out_feedback[i].statusword & Cia402StatuswordBits::Fault) != 0U ||
                out_feedback[i].state == Cia402State::Fault ||
                out_feedback[i].state == Cia402State::FaultReactionActive) {
                faulted_ = true;
                fault_reason_ = "CiA 402 drive fault on axis " + std::to_string(i) +
                                " (error_flags=0x" + std::to_string(out_feedback[i].error_flags) + ")";
                return false;
            }
        }
    }

    return true;
}

int64_t EtherCatMasterActuatorDriver::dc_phase_error_ns() const noexcept {
    return dc_sync_ ? dc_sync_->compute_phase_error_ns() : 0;
}

int64_t EtherCatMasterActuatorDriver::dc_compensated_cycle_ns() const noexcept {
    return dc_sync_ ? dc_sync_->compute_compensated_cycle_ns() : static_cast<int64_t>(1'000'000'000U / pacer_hz_);
}

} // namespace SurgicalCore::Robotics
