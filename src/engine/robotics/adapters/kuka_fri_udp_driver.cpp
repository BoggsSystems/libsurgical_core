#include "surgical_core/robotics/adapters/kuka_fri_udp_driver.hpp"
#include "udp_arm_common.hpp"
#include "hal_driver_registry.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace SurgicalCore::Robotics {

namespace {

constexpr size_t kUdpScratchBytes = 512U;

inline RobotOperatingState map_fri_session_to_operating_state(
    KukaFriSessionState session,
    bool is_faulted,
    bool is_ready) noexcept
{
    if (is_faulted) {
        return RobotOperatingState::Faulted;
    }
    switch (session) {
        case KukaFriSessionState::IDLE:
            return RobotOperatingState::Disabled;
        case KukaFriSessionState::MONITORING_WAIT:
            return RobotOperatingState::Monitoring;
        case KukaFriSessionState::MONITORING_READY:
            return is_ready ? RobotOperatingState::Homed : RobotOperatingState::Monitoring;
        case KukaFriSessionState::COMMANDING_WAIT:
            return RobotOperatingState::Homed;
        case KukaFriSessionState::COMMANDING_ACTIVE:
            return RobotOperatingState::Commanding;
    }
    return RobotOperatingState::Disconnected;
}

} // namespace

// ============================================================================
// KukaFriWireCodec
// ============================================================================

uint32_t KukaFriWireCodec::compute_crc32(const void* data, size_t len) noexcept {
    return Detail::crc32_ieee(data, len);
}

bool KukaFriWireCodec::encode_state(
    KukaFriStatePacket pkt,
    uint8_t* out_buf,
    size_t max_len,
    size_t& out_len) noexcept
{
    if (out_buf == nullptr || max_len < sizeof(KukaFriStatePacket)) {
        return false;
    }
    pkt.magic[0] = 'K';
    pkt.magic[1] = 'F';
    pkt.magic[2] = 'R';
    pkt.magic[3] = 'I';
    pkt.msg_type = 1U;
    pkt.crc32 = compute_crc32(&pkt, offsetof(KukaFriStatePacket, crc32));
    std::memcpy(out_buf, &pkt, sizeof(KukaFriStatePacket));
    out_len = sizeof(KukaFriStatePacket);
    return true;
}

bool KukaFriWireCodec::decode_state(
    const uint8_t* buf,
    size_t len,
    KukaFriStatePacket& out_pkt) noexcept
{
    if (buf == nullptr || len != sizeof(KukaFriStatePacket)) {
        return false;
    }
    KukaFriStatePacket pkt{};
    std::memcpy(&pkt, buf, sizeof(KukaFriStatePacket));
    if (pkt.magic[0] != 'K' || pkt.magic[1] != 'F' ||
        pkt.magic[2] != 'R' || pkt.magic[3] != 'I') {
        return false;
    }
    if (pkt.msg_type != 1U ||
        pkt.session_state > static_cast<uint8_t>(KukaFriSessionState::COMMANDING_ACTIVE)) {
        return false;
    }
    const uint32_t expected_crc = compute_crc32(&pkt, offsetof(KukaFriStatePacket, crc32));
    if (pkt.crc32 != expected_crc) {
        return false;
    }
    out_pkt = pkt;
    return true;
}

bool KukaFriWireCodec::encode_command(
    KukaFriCommandPacket pkt,
    uint8_t* out_buf,
    size_t max_len,
    size_t& out_len) noexcept
{
    if (out_buf == nullptr || max_len < sizeof(KukaFriCommandPacket)) {
        return false;
    }
    pkt.magic[0] = 'K';
    pkt.magic[1] = 'F';
    pkt.magic[2] = 'R';
    pkt.magic[3] = 'I';
    pkt.msg_type = 2U;
    pkt.crc32 = compute_crc32(&pkt, offsetof(KukaFriCommandPacket, crc32));
    std::memcpy(out_buf, &pkt, sizeof(KukaFriCommandPacket));
    out_len = sizeof(KukaFriCommandPacket);
    return true;
}

bool KukaFriWireCodec::decode_command(
    const uint8_t* buf,
    size_t len,
    KukaFriCommandPacket& out_pkt) noexcept
{
    if (buf == nullptr || len != sizeof(KukaFriCommandPacket)) {
        return false;
    }
    KukaFriCommandPacket pkt{};
    std::memcpy(&pkt, buf, sizeof(KukaFriCommandPacket));
    if (pkt.magic[0] != 'K' || pkt.magic[1] != 'F' ||
        pkt.magic[2] != 'R' || pkt.magic[3] != 'I') {
        return false;
    }
    if (pkt.msg_type != 2U ||
        pkt.requested_session_state > static_cast<uint8_t>(KukaFriSessionState::COMMANDING_ACTIVE)) {
        return false;
    }
    const uint32_t expected_crc = compute_crc32(&pkt, offsetof(KukaFriCommandPacket, crc32));
    if (pkt.crc32 != expected_crc) {
        return false;
    }
    out_pkt = pkt;
    return true;
}

// ============================================================================
// KukaFriUdpDriver
// ============================================================================

KukaFriUdpDriver::KukaFriUdpDriver(KukaFriUdpConfig cfg)
    : cfg_(std::move(cfg))
    , pacing_ms_(std::clamp<uint16_t>(cfg_.pacing_ms, 1U, 5U))
    , robot_model_(SerialRobotModel::make_7dof_surgical_arm()) {}

KukaFriUdpDriver::~KukaFriUdpDriver() {
    disconnect();
}

uint32_t KukaFriUdpDriver::nominal_rate_hz() const noexcept {
    return 1000U / static_cast<uint32_t>(pacing_ms_);
}

bool KukaFriUdpDriver::connect() {
    if (is_connected()) {
        return true;
    }

    // Pre-allocate all hot-path buffers and SPSC ring here so poll_state() / send_command() never allocate.
    rx_scratch_.assign(kUdpScratchBytes, 0U);
    tx_scratch_.assign(kUdpScratchBytes, 0U);
    fk_q_scratch_.assign(MAX_ROBOT_ARM_DOF, 0.0f);
    if (!rx_ring_) {
        rx_ring_ = std::make_unique<SurgicalCore::HAL::LockFreeRingBuffer<RobotArmState, kStateRingCapacity>>();
    } else {
        rx_ring_->reset();
    }

    sockaddr_in remote{};
    remote_endpoint_valid_ = Detail::resolve_ipv4_endpoint(cfg_.remote_ipv4, cfg_.remote_port, remote);
    Detail::store_sockaddr(remote_addr_storage_, remote);

    uint16_t bound = 0U;
    sock_fd_ = Detail::open_nonblocking_udp_socket(
        cfg_.local_bind_ipv4,
        cfg_.local_bind_port,
        262144,
        bound);
    if (sock_fd_ < 0) {
        return false;
    }

    bound_port_.store(bound, std::memory_order_release);
    connected_.store(true, std::memory_order_release);
    faulted_.store(false, std::memory_order_release);
    quick_stopped_.store(false, std::memory_order_release);
    session_state_.store(KukaFriSessionState::MONITORING_WAIT, std::memory_order_release);

    last_rx_seq_ = 0ULL;
    tx_seq_ = 0ULL;
    has_valid_state_ = false;
    safety_hold_latched_ = false;
    hold_q_rad_.fill(0.0f);
    last_tau_ext_nm_.fill(0.0f);
    last_state_ = RobotArmState{};

    if (remote_endpoint_valid_ && cfg_.remote_port != 0U) {
        const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};
        (void)send_command_packet(
            KukaFriSessionState::MONITORING_WAIT,
            RobotControlMode::HoldPosition,
            0U,
            zeros,
            zeros,
            zeros,
            Detail::monotonic_steady_ns());

        if (cfg_.connect_wait_ms > 0U) {
            const uint64_t deadline_ns = Detail::monotonic_steady_ns() +
                                         static_cast<uint64_t>(cfg_.connect_wait_ms) * 1'000'000ULL;
            RobotArmState st{};
            while (Detail::monotonic_steady_ns() < deadline_ns) {
                (void)poll_state(st);
                const auto sess = session_state_.load(std::memory_order_acquire);
                if (sess == KukaFriSessionState::MONITORING_READY ||
                    sess == KukaFriSessionState::COMMANDING_ACTIVE) {
                    break;
                }
                if (sess == KukaFriSessionState::MONITORING_WAIT) {
                    (void)send_command_packet(
                        KukaFriSessionState::MONITORING_WAIT,
                        RobotControlMode::HoldPosition,
                        0U,
                        zeros,
                        zeros,
                        zeros,
                        Detail::monotonic_steady_ns());
                }
                std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
        }
    }

    return true;
}

void KukaFriUdpDriver::disconnect() {
    connected_.store(false, std::memory_order_release);
    session_state_.store(KukaFriSessionState::IDLE, std::memory_order_release);
    bound_port_.store(0U, std::memory_order_release);
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    if (rx_ring_) {
        rx_ring_->reset();
    }
    has_valid_state_ = false;
    safety_hold_latched_ = false;
}

bool KukaFriUdpDriver::enable_servo() {
    if (!is_connected() || is_faulted()) {
        return false;
    }
    quick_stopped_.store(false, std::memory_order_release);
    safety_hold_latched_ = false;

    const std::array<float, MAX_ROBOT_ARM_DOF> q_hold =
        has_valid_state_ ? last_state_.q_rad : hold_q_rad_;
    const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};

    const uint64_t deadline_ns = Detail::monotonic_steady_ns() +
                                 static_cast<uint64_t>(std::max<uint32_t>(cfg_.handshake_timeout_ms, 50U)) * 1'000'000ULL;
    RobotArmState st{};
    while (Detail::monotonic_steady_ns() < deadline_ns) {
        (void)poll_state(st);
        if (is_faulted()) {
            return false;
        }
        const auto sess = session_state_.load(std::memory_order_acquire);
        if (sess == KukaFriSessionState::COMMANDING_ACTIVE) {
            return true;
        }
        const auto req = (sess == KukaFriSessionState::IDLE || sess == KukaFriSessionState::MONITORING_WAIT)
                             ? KukaFriSessionState::MONITORING_WAIT
                             : KukaFriSessionState::COMMANDING_ACTIVE;
        (void)send_command_packet(
            req,
            RobotControlMode::HoldPosition,
            KUKA_FRI_CMD_FLAG_SAFETY_GATE,
            has_valid_state_ ? last_state_.q_rad : q_hold,
            zeros,
            zeros,
            Detail::monotonic_steady_ns());
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    return session_state_.load(std::memory_order_acquire) == KukaFriSessionState::COMMANDING_ACTIVE;
}

bool KukaFriUdpDriver::quick_stop() {
    if (!is_connected()) {
        return false;
    }
    quick_stopped_.store(true, std::memory_order_release);
    safety_hold_latched_ = true;
    hold_q_rad_ = has_valid_state_ ? last_state_.q_rad : hold_q_rad_;

    const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};
    (void)send_command_packet(
        KukaFriSessionState::MONITORING_READY,
        RobotControlMode::HoldPosition,
        KUKA_FRI_CMD_FLAG_QUICK_STOP,
        hold_q_rad_,
        zeros,
        zeros,
        Detail::monotonic_steady_ns());

    if (session_state_.load(std::memory_order_acquire) == KukaFriSessionState::COMMANDING_ACTIVE ||
        session_state_.load(std::memory_order_acquire) == KukaFriSessionState::COMMANDING_WAIT) {
        session_state_.store(KukaFriSessionState::MONITORING_READY, std::memory_order_release);
    }
    return true;
}

uint32_t KukaFriUdpDriver::drain_socket_nonblocking() noexcept {
    if (sock_fd_ < 0 || !is_connected() || !rx_ring_ || rx_scratch_.empty()) {
        return 0U;
    }

    uint32_t valid_count = 0U;
    for (uint32_t iter = 0; iter < 256U; ++iter) {
        sockaddr_in src_addr{};
        socklen_t src_len = sizeof(src_addr);
        const ssize_t n = ::recvfrom(
            sock_fd_,
            rx_scratch_.data(),
            rx_scratch_.size(),
            MSG_DONTWAIT,
            reinterpret_cast<sockaddr*>(&src_addr),
            &src_len);
        if (n < 0) {
            break;
        }

        KukaFriStatePacket pkt{};
        if (!KukaFriWireCodec::decode_state(rx_scratch_.data(), static_cast<size_t>(n), pkt)) {
            bad_packets_received_.fetch_add(1U, std::memory_order_relaxed);
            continue;
        }
        if (pkt.seq_id == 0ULL || pkt.seq_id <= last_rx_seq_) {
            continue;
        }
        last_rx_seq_ = pkt.seq_id;
        packets_received_.fetch_add(1U, std::memory_order_relaxed);

        const auto sess = static_cast<KukaFriSessionState>(pkt.session_state);
        session_state_.store(sess, std::memory_order_release);

        const bool pkt_fault = (pkt.flags & KUKA_FRI_STATE_FLAG_FAULTED) != 0U;
        const bool pkt_estop = (pkt.flags & KUKA_FRI_STATE_FLAG_SAFETY_STOP) != 0U;
        const bool pkt_ready = (pkt.flags & KUKA_FRI_STATE_FLAG_READY) != 0U;
        if (pkt_fault) {
            faulted_.store(true, std::memory_order_release);
        }

        RobotArmState st{};
        st.hw_timestamp_ns = (pkt.hw_timestamp_ns != 0ULL) ? pkt.hw_timestamp_ns : Detail::monotonic_steady_ns();
        st.seq_id = pkt.seq_id;
        st.dof = MAX_ROBOT_ARM_DOF;
        st.is_faulted = pkt_fault || faulted_.load(std::memory_order_acquire);
        st.reflex_or_estop_active = pkt_estop || st.is_faulted;
        st.is_ready = pkt_ready && !st.is_faulted;
        st.operating_state = map_fri_session_to_operating_state(sess, st.is_faulted, st.is_ready);
        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            st.q_rad[i] = pkt.q_rad[i];
            st.dq_rad_s[i] = pkt.dq_rad_s[i];
            st.tau_nm[i] = pkt.tau_nm[i];
            last_tau_ext_nm_[i] = pkt.tau_ext_nm[i];
        }
        Detail::compute_7dof_fk_row_major_mm(robot_model_, st.q_rad, fk_q_scratch_, st.T_base_ee);

        // Map joint external torque residuals into 6D wrench summary (for HAL force telemetry).
        double ext_sq = 0.0;
        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            ext_sq += static_cast<double>(pkt.tau_ext_nm[i]) * static_cast<double>(pkt.tau_ext_nm[i]);
        }
        st.external_wrench_6d[0] = static_cast<float>(std::sqrt(ext_sq));
        st.external_wrench_6d[3] = pkt.tau_ext_nm[4];
        st.external_wrench_6d[4] = pkt.tau_ext_nm[5];
        st.external_wrench_6d[5] = pkt.tau_ext_nm[6];
        st.tracking_quality = st.is_faulted ? 0.0f : std::clamp(pkt.tracking_quality, 0.0f, 1.0f);

        RobotArmState* slot = rx_ring_->claim_write_slot();
        if (slot == nullptr) {
            rx_ring_->consume();
            slot = rx_ring_->claim_write_slot();
        }
        if (slot != nullptr) {
            *slot = st;
            rx_ring_->commit_write_slot();
            ++valid_count;
        }
    }
    return valid_count;
}

bool KukaFriUdpDriver::poll_state(RobotArmState& out_state) noexcept {
    if (!is_connected() || !rx_ring_) {
        return false;
    }
    (void)drain_socket_nonblocking();

    bool popped = false;
    while (const RobotArmState* item = rx_ring_->peek()) {
        last_state_ = *item;
        rx_ring_->consume();
        has_valid_state_ = true;
        popped = true;
    }

    if (has_valid_state_) {
        out_state = last_state_;
    }
    return popped;
}

bool KukaFriUdpDriver::send_command_packet(
    KukaFriSessionState requested_session,
    RobotControlMode mode,
    uint8_t flags,
    const std::array<float, MAX_ROBOT_ARM_DOF>& q_target,
    const std::array<float, MAX_ROBOT_ARM_DOF>& dq_target,
    const std::array<float, MAX_ROBOT_ARM_DOF>& tau_ff,
    uint64_t timestamp_ns) noexcept
{
    if (sock_fd_ < 0 || !remote_endpoint_valid_ || tx_scratch_.size() < sizeof(KukaFriCommandPacket)) {
        return false;
    }

    KukaFriCommandPacket pkt{};
    pkt.requested_session_state = static_cast<uint8_t>(requested_session);
    pkt.control_mode = static_cast<uint8_t>(mode);
    pkt.flags = flags;
    pkt.pacing_ms = pacing_ms_;
    pkt.seq_id = ++tx_seq_;
    pkt.command_timestamp_ns = (timestamp_ns != 0ULL) ? timestamp_ns : Detail::monotonic_steady_ns();
    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        pkt.q_target_rad[i] = q_target[i];
        pkt.dq_target_rad_s[i] = dq_target[i];
        pkt.tau_ff_nm[i] = tau_ff[i];
    }

    size_t wire_len = 0U;
    if (!KukaFriWireCodec::encode_command(pkt, tx_scratch_.data(), tx_scratch_.size(), wire_len)) {
        return false;
    }
    const sockaddr_in dst = Detail::load_sockaddr(remote_addr_storage_);
    if (!Detail::send_udp_datagram(sock_fd_, dst, tx_scratch_.data(), wire_len)) {
        return false;
    }
    commands_sent_.fetch_add(1U, std::memory_order_relaxed);
    return true;
}

bool KukaFriUdpDriver::send_command(const RobotArmCommand& cmd) noexcept {
    if (!is_connected() || is_faulted()) {
        return false;
    }

    const uint64_t ts = (cmd.command_timestamp_ns != 0ULL)
                            ? cmd.command_timestamp_ns
                            : Detail::monotonic_steady_ns();

    if (!cmd.safety_gate || quick_stopped_.load(std::memory_order_acquire)) {
        if (!safety_hold_latched_) {
            hold_q_rad_ = has_valid_state_ ? last_state_.q_rad : hold_q_rad_;
            safety_hold_latched_ = true;
        }
        const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};
        const uint8_t flags = quick_stopped_.load(std::memory_order_acquire)
                                  ? KUKA_FRI_CMD_FLAG_QUICK_STOP
                                  : 0U;
        return send_command_packet(
            KukaFriSessionState::MONITORING_READY,
            RobotControlMode::HoldPosition,
            flags,
            hold_q_rad_,
            zeros,
            zeros,
            ts);
    }

    safety_hold_latched_ = false;
    const auto sess = session_state_.load(std::memory_order_acquire);
    if (sess != KukaFriSessionState::COMMANDING_ACTIVE &&
        sess != KukaFriSessionState::COMMANDING_WAIT) {
        return false;
    }

    std::array<float, MAX_ROBOT_ARM_DOF> q_tgt = cmd.q_target_rad;
    std::array<float, MAX_ROBOT_ARM_DOF> dq_tgt = cmd.dq_target_rad_s;
    std::array<float, MAX_ROBOT_ARM_DOF> tau_tgt = cmd.tau_ff_nm;
    RobotControlMode effective_mode = cmd.mode;

    if (cmd.mode == RobotControlMode::HoldPosition) {
        if (has_valid_state_) {
            q_tgt = last_state_.q_rad;
        }
        dq_tgt.fill(0.0f);
        tau_tgt.fill(0.0f);
    } else if (cmd.mode == RobotControlMode::CartesianPose) {
        const std::array<float, MAX_ROBOT_ARM_DOF> seed =
            has_valid_state_ ? last_state_.q_rad : hold_q_rad_;
        q_tgt = Detail::solve_7dof_cartesian_ik_noalloc(robot_model_, seed, cmd.T_target_base_ee, 16);
        dq_tgt.fill(0.0f);
        effective_mode = RobotControlMode::JointPosition;
    }

    return send_command_packet(
        KukaFriSessionState::COMMANDING_ACTIVE,
        effective_mode,
        KUKA_FRI_CMD_FLAG_SAFETY_GATE,
        q_tgt,
        dq_tgt,
        tau_tgt,
        ts);
}

// ============================================================================
// SimulatedKukaFriPeer
// ============================================================================

SimulatedKukaFriPeer::SimulatedKukaFriPeer()
    : SimulatedKukaFriPeer(Config{}) {}

SimulatedKukaFriPeer::SimulatedKukaFriPeer(Config cfg)
    : cfg_(std::move(cfg))
    , pacing_ms_(std::clamp<uint16_t>(cfg_.pacing_ms, 1U, 5U))
    , q_rad_(cfg_.initial_q_rad)
    , q_target_rad_(cfg_.initial_q_rad)
    , rx_buf_(kUdpScratchBytes, 0U)
    , tx_buf_(kUdpScratchBytes, 0U) {}

SimulatedKukaFriPeer::~SimulatedKukaFriPeer() {
    stop();
}

bool SimulatedKukaFriPeer::start() {
    if (is_running()) {
        return true;
    }
    uint16_t port = 0U;
    sock_fd_ = Detail::open_nonblocking_udp_socket(cfg_.bind_ipv4, cfg_.bind_port, 262144, port);
    if (sock_fd_ < 0) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(state_mutex_);
        q_rad_ = cfg_.initial_q_rad;
        q_target_rad_ = cfg_.initial_q_rad;
        dq_rad_s_.fill(0.0f);
        tau_nm_.fill(0.0f);
        tau_ext_nm_.fill(0.0f);
        dq_target_rad_s_.fill(0.0f);
        tau_ff_nm_.fill(0.0f);
        has_client_ = false;
        last_cmd_seq_ = 0ULL;
        tx_seq_ = 0ULL;
        monitor_wait_ticks_ = 0U;
        command_wait_ticks_ = 0U;
        hold_active_ = true;
        active_mode_ = RobotControlMode::HoldPosition;
    }
    session_state_.store(KukaFriSessionState::IDLE, std::memory_order_release);
    bound_port_.store(port, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    worker_ = std::thread(&SimulatedKukaFriPeer::worker_loop, this);
    return true;
}

void SimulatedKukaFriPeer::stop() {
    running_.store(false, std::memory_order_release);
    if (worker_.joinable()) {
        worker_.join();
    }
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    bound_port_.store(0U, std::memory_order_release);
    session_state_.store(KukaFriSessionState::IDLE, std::memory_order_release);
}

std::array<float, MAX_ROBOT_ARM_DOF> SimulatedKukaFriPeer::current_q_rad() const noexcept {
    std::lock_guard<std::mutex> lk(state_mutex_);
    return q_rad_;
}

void SimulatedKukaFriPeer::inject_external_torque(
    const std::array<float, MAX_ROBOT_ARM_DOF>& tau_ext_nm) noexcept
{
    std::lock_guard<std::mutex> lk(state_mutex_);
    tau_ext_nm_ = tau_ext_nm;
}

void SimulatedKukaFriPeer::worker_loop() {
    while (running_.load(std::memory_order_acquire)) {
        step_once();
        std::this_thread::sleep_for(std::chrono::milliseconds(pacing_ms_));
    }
}

void SimulatedKukaFriPeer::step_once() {
    if (sock_fd_ < 0) {
        return;
    }

    const auto links = SerialRobotModel::make_7dof_surgical_arm().links();
    std::lock_guard<std::mutex> lk(state_mutex_);

    // 1. Drain incoming command packets
    for (uint32_t iter = 0; iter < 64U; ++iter) {
        sockaddr_in src_addr{};
        socklen_t src_len = sizeof(src_addr);
        const ssize_t n = ::recvfrom(
            sock_fd_,
            rx_buf_.data(),
            rx_buf_.size(),
            MSG_DONTWAIT,
            reinterpret_cast<sockaddr*>(&src_addr),
            &src_len);
        if (n < 0) {
            break;
        }

        KukaFriCommandPacket cmd{};
        if (!KukaFriWireCodec::decode_command(rx_buf_.data(), static_cast<size_t>(n), cmd)) {
            continue;
        }
        Detail::store_sockaddr(client_addr_storage_, src_addr);
        has_client_ = true;
        if (cmd.seq_id <= last_cmd_seq_ && last_cmd_seq_ != 0ULL) {
            continue;
        }
        last_cmd_seq_ = cmd.seq_id;
        rx_commands_.fetch_add(1U, std::memory_order_relaxed);

        const bool safety_gate = (cmd.flags & KUKA_FRI_CMD_FLAG_SAFETY_GATE) != 0U;
        const bool quick_stop = (cmd.flags & KUKA_FRI_CMD_FLAG_QUICK_STOP) != 0U;
        last_rx_safety_gate_.store(safety_gate, std::memory_order_release);

        const auto req = static_cast<KukaFriSessionState>(cmd.requested_session_state);
        const auto cur = session_state_.load(std::memory_order_acquire);

        if (fault_injected_.load(std::memory_order_acquire)) {
            hold_active_ = true;
            session_state_.store(KukaFriSessionState::MONITORING_WAIT, std::memory_order_release);
            continue;
        }

        if (quick_stop) {
            hold_active_ = true;
            q_target_rad_ = q_rad_;
            dq_target_rad_s_.fill(0.0f);
            tau_ff_nm_.fill(0.0f);
            active_mode_ = RobotControlMode::HoldPosition;
            session_state_.store(KukaFriSessionState::MONITORING_READY, std::memory_order_release);
            continue;
        }

        if (cur == KukaFriSessionState::IDLE) {
            session_state_.store(KukaFriSessionState::MONITORING_WAIT, std::memory_order_release);
            monitor_wait_ticks_ = 0U;
        } else if (cur == KukaFriSessionState::MONITORING_READY &&
                   (req == KukaFriSessionState::COMMANDING_WAIT ||
                    req == KukaFriSessionState::COMMANDING_ACTIVE)) {
            session_state_.store(KukaFriSessionState::COMMANDING_WAIT, std::memory_order_release);
            command_wait_ticks_ = 0U;
        } else if (req == KukaFriSessionState::MONITORING_READY &&
                   cur == KukaFriSessionState::COMMANDING_ACTIVE) {
            session_state_.store(KukaFriSessionState::MONITORING_READY, std::memory_order_release);
        }

        if (!safety_gate) {
            hold_active_ = true;
            q_target_rad_ = q_rad_;
            dq_target_rad_s_.fill(0.0f);
            tau_ff_nm_.fill(0.0f);
            active_mode_ = RobotControlMode::HoldPosition;
        } else if (session_state_.load(std::memory_order_acquire) == KukaFriSessionState::COMMANDING_ACTIVE) {
            active_mode_ = static_cast<RobotControlMode>(cmd.control_mode);
            hold_active_ = (active_mode_ == RobotControlMode::HoldPosition);
            for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
                q_target_rad_[i] = std::clamp(cmd.q_target_rad[i], links[i].min_q_rad, links[i].max_q_rad);
                dq_target_rad_s_[i] = cmd.dq_target_rad_s[i];
                tau_ff_nm_[i] = cmd.tau_ff_nm[i];
            }
        }
    }

    // 2. Advance FRI session handshake state machine deterministically
    const bool faulted = fault_injected_.load(std::memory_order_acquire);
    auto sess = session_state_.load(std::memory_order_acquire);
    if (faulted) {
        sess = KukaFriSessionState::MONITORING_WAIT;
        session_state_.store(sess, std::memory_order_release);
    } else if (has_client_) {
        if (sess == KukaFriSessionState::MONITORING_WAIT) {
            if (++monitor_wait_ticks_ >= 1U) {
                sess = KukaFriSessionState::MONITORING_READY;
                session_state_.store(sess, std::memory_order_release);
            }
        } else if (sess == KukaFriSessionState::COMMANDING_WAIT) {
            if (++command_wait_ticks_ >= 1U) {
                sess = KukaFriSessionState::COMMANDING_ACTIVE;
                session_state_.store(sess, std::memory_order_release);
            }
        }
    }

    // 3. Deterministic 7-DoF kinematic integration
    const float dt_s = static_cast<float>(pacing_ms_) * 0.001f;
    constexpr float kMaxJointRate = 4.0f; // rad/s
    constexpr float kPosGain = 18.0f;     // 1/s

    if (faulted || hold_active_ || sess != KukaFriSessionState::COMMANDING_ACTIVE ||
        !last_rx_safety_gate_.load(std::memory_order_acquire)) {
        dq_rad_s_.fill(0.0f);
        tau_nm_.fill(0.0f);
    } else {
        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            float vel = 0.0f;
            if (active_mode_ == RobotControlMode::JointVelocity) {
                vel = std::clamp(dq_target_rad_s_[i], -kMaxJointRate, kMaxJointRate);
            } else if (active_mode_ == RobotControlMode::JointTorque) {
                vel = std::clamp(tau_ff_nm_[i] * 0.1f, -kMaxJointRate, kMaxJointRate);
            } else {
                const float err = q_target_rad_[i] - q_rad_[i];
                vel = std::clamp(err * kPosGain, -kMaxJointRate, kMaxJointRate);
            }
            const float next_q = std::clamp(q_rad_[i] + vel * dt_s, links[i].min_q_rad, links[i].max_q_rad);
            dq_rad_s_[i] = (next_q - q_rad_[i]) / dt_s;
            q_rad_[i] = next_q;
            tau_nm_[i] = tau_ff_nm_[i] + 0.5f * dq_rad_s_[i] + tau_ext_nm_[i];
        }
    }

    // 4. Transmit cyclic state packet unless simulating >50 ms dropout
    if (!has_client_ || dropout_active_.load(std::memory_order_acquire)) {
        return;
    }

    KukaFriStatePacket st{};
    st.session_state = static_cast<uint8_t>(sess);
    st.control_mode = static_cast<uint8_t>(active_mode_);
    st.pacing_ms = pacing_ms_;
    uint8_t flags = 0U;
    if (!faulted && (sess == KukaFriSessionState::MONITORING_READY ||
                     sess == KukaFriSessionState::COMMANDING_WAIT ||
                     sess == KukaFriSessionState::COMMANDING_ACTIVE)) {
        flags |= KUKA_FRI_STATE_FLAG_READY;
    }
    if (faulted) {
        flags |= KUKA_FRI_STATE_FLAG_FAULTED | KUKA_FRI_STATE_FLAG_SAFETY_STOP;
    }
    if (hold_active_) {
        flags |= KUKA_FRI_STATE_FLAG_HOLD_ACTIVE;
    }
    st.flags = flags;
    st.seq_id = ++tx_seq_;
    st.hw_timestamp_ns = Detail::monotonic_steady_ns();
    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        st.q_rad[i] = q_rad_[i];
        st.dq_rad_s[i] = dq_rad_s_[i];
        st.tau_nm[i] = tau_nm_[i];
        st.tau_ext_nm[i] = tau_ext_nm_[i];
    }
    st.tracking_quality = faulted ? 0.0f : 1.0f;

    size_t wire_len = 0U;
    if (KukaFriWireCodec::encode_state(st, tx_buf_.data(), tx_buf_.size(), wire_len)) {
        const sockaddr_in dst = Detail::load_sockaddr(client_addr_storage_);
        if (Detail::send_udp_datagram(sock_fd_, dst, tx_buf_.data(), wire_len)) {
            tx_states_.fetch_add(1U, std::memory_order_relaxed);
        }
    }
}

// ============================================================================
// Factory
// ============================================================================

std::shared_ptr<KukaFriUdpDriver> create_kuka_fri_from_json(const std::string& json_config) {
    SurgicalCore::HAL::JsonConfigParser p(json_config);
    KukaFriUdpConfig cfg{};
    cfg.local_bind_ipv4 = p.get_string("local_bind_ipv4", p.get_string("bind_ipv4", cfg.local_bind_ipv4));
    const uint64_t local_port = p.get_uint("local_bind_port", p.get_uint("bind_port", cfg.local_bind_port));
    cfg.local_bind_port = static_cast<uint16_t>(local_port);
    cfg.remote_ipv4 = p.get_string("remote_ipv4", cfg.remote_ipv4);
    cfg.remote_port = static_cast<uint16_t>(p.get_uint("remote_port", cfg.remote_port));
    const uint64_t pacing = p.get_uint("pacing_ms", p.get_uint("sample_time_ms", cfg.pacing_ms));
    cfg.pacing_ms = static_cast<uint16_t>(std::clamp<uint64_t>(pacing, 1ULL, 5ULL));
    cfg.handshake_timeout_ms = static_cast<uint32_t>(p.get_uint("handshake_timeout_ms", cfg.handshake_timeout_ms));
    cfg.connect_wait_ms = static_cast<uint32_t>(p.get_uint("connect_wait_ms", cfg.connect_wait_ms));

    auto drv = std::make_shared<KukaFriUdpDriver>(cfg);
    if (p.get_bool("auto_connect", false)) {
        (void)drv->connect();
    }
    return drv;
}

} // namespace SurgicalCore::Robotics
