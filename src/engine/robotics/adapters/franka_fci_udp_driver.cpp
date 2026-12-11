#include "surgical_core/robotics/adapters/franka_fci_udp_driver.hpp"
#include "udp_arm_common.hpp"
#include "hal_driver_registry.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include <dlfcn.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace SurgicalCore::Robotics {

namespace {

constexpr size_t kUdpScratchBytes = 1024U;

inline void row_major_mm_to_col_major_meters(
    const std::array<float, 16>& row_mm,
    double (&out_col_m)[16]) noexcept
{
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            out_col_m[c * 4 + r] = static_cast<double>(row_mm[static_cast<size_t>(r * 4 + c)]);
        }
        out_col_m[r * 4 + 3] = 0.0;
    }
    out_col_m[12] = static_cast<double>(row_mm[3]) * 0.001;
    out_col_m[13] = static_cast<double>(row_mm[7]) * 0.001;
    out_col_m[14] = static_cast<double>(row_mm[11]) * 0.001;
    out_col_m[15] = 1.0;
}

inline bool col_major_meters_to_row_major_mm(
    const double (&col_m)[16],
    std::array<float, 16>& out_row_mm) noexcept
{
    double norm_sq = 0.0;
    for (int i = 0; i < 16; ++i) {
        norm_sq += col_m[i] * col_m[i];
    }
    if (norm_sq < 1e-12) {
        return false;
    }
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            out_row_mm[static_cast<size_t>(r * 4 + c)] = static_cast<float>(col_m[c * 4 + r]);
        }
    }
    out_row_mm[3] = static_cast<float>(col_m[12] * 1000.0);
    out_row_mm[7] = static_cast<float>(col_m[13] * 1000.0);
    out_row_mm[11] = static_cast<float>(col_m[14] * 1000.0);
    out_row_mm[12] = 0.0f;
    out_row_mm[13] = 0.0f;
    out_row_mm[14] = 0.0f;
    out_row_mm[15] = 1.0f;
    return true;
}

inline RobotOperatingState map_franka_mode_to_operating_state(
    FrankaRobotMode mode,
    bool reflex_latched,
    bool is_ready) noexcept
{
    if (reflex_latched || mode == FrankaRobotMode::Reflex) {
        return RobotOperatingState::Faulted;
    }
    switch (mode) {
        case FrankaRobotMode::Move:
            return RobotOperatingState::Commanding;
        case FrankaRobotMode::Idle:
        case FrankaRobotMode::Guiding:
            return is_ready ? RobotOperatingState::Homed : RobotOperatingState::Monitoring;
        case FrankaRobotMode::AutomaticErrorRecovery:
            return RobotOperatingState::Monitoring;
        case FrankaRobotMode::UserStopped:
        case FrankaRobotMode::Other:
            return RobotOperatingState::Disabled;
        case FrankaRobotMode::Reflex:
            return RobotOperatingState::Faulted;
    }
    return RobotOperatingState::Disconnected;
}

template <typename FnPtr>
bool resolve_shim_symbol(void* handle, const char* name, FnPtr& out_fn) noexcept {
    void* sym = ::dlsym(handle, name);
    if (sym == nullptr) {
        return false;
    }
    std::memcpy(&out_fn, &sym, sizeof(out_fn));
    return true;
}

} // namespace

// ============================================================================
// FrankaFciWireCodec
// ============================================================================

uint32_t FrankaFciWireCodec::compute_crc32(const void* data, size_t len) noexcept {
    return Detail::crc32_ieee(data, len);
}

bool FrankaFciWireCodec::encode_state(
    FrankaFciStatePacket pkt,
    uint8_t* out_buf,
    size_t max_len,
    size_t& out_len) noexcept
{
    if (out_buf == nullptr || max_len < sizeof(FrankaFciStatePacket)) {
        return false;
    }
    pkt.magic[0] = 'F';
    pkt.magic[1] = 'R';
    pkt.magic[2] = '3';
    pkt.magic[3] = 'F';
    pkt.msg_type = 1U;
    pkt.crc32 = compute_crc32(&pkt, offsetof(FrankaFciStatePacket, crc32));
    std::memcpy(out_buf, &pkt, sizeof(FrankaFciStatePacket));
    out_len = sizeof(FrankaFciStatePacket);
    return true;
}

bool FrankaFciWireCodec::decode_state(
    const uint8_t* buf,
    size_t len,
    FrankaFciStatePacket& out_pkt) noexcept
{
    if (buf == nullptr || len != sizeof(FrankaFciStatePacket)) {
        return false;
    }
    FrankaFciStatePacket pkt{};
    std::memcpy(&pkt, buf, sizeof(FrankaFciStatePacket));
    if (pkt.magic[0] != 'F' || pkt.magic[1] != 'R' ||
        pkt.magic[2] != '3' || pkt.magic[3] != 'F') {
        return false;
    }
    if (pkt.msg_type != 1U ||
        pkt.robot_mode > static_cast<uint8_t>(FrankaRobotMode::AutomaticErrorRecovery)) {
        return false;
    }
    const uint32_t expected_crc = compute_crc32(&pkt, offsetof(FrankaFciStatePacket, crc32));
    if (pkt.crc32 != expected_crc) {
        return false;
    }
    out_pkt = pkt;
    return true;
}

bool FrankaFciWireCodec::encode_command(
    FrankaFciCommandPacket pkt,
    uint8_t* out_buf,
    size_t max_len,
    size_t& out_len) noexcept
{
    if (out_buf == nullptr || max_len < sizeof(FrankaFciCommandPacket)) {
        return false;
    }
    pkt.magic[0] = 'F';
    pkt.magic[1] = 'R';
    pkt.magic[2] = '3';
    pkt.magic[3] = 'F';
    pkt.msg_type = 2U;
    pkt.crc32 = compute_crc32(&pkt, offsetof(FrankaFciCommandPacket, crc32));
    std::memcpy(out_buf, &pkt, sizeof(FrankaFciCommandPacket));
    out_len = sizeof(FrankaFciCommandPacket);
    return true;
}

bool FrankaFciWireCodec::decode_command(
    const uint8_t* buf,
    size_t len,
    FrankaFciCommandPacket& out_pkt) noexcept
{
    if (buf == nullptr || len != sizeof(FrankaFciCommandPacket)) {
        return false;
    }
    FrankaFciCommandPacket pkt{};
    std::memcpy(&pkt, buf, sizeof(FrankaFciCommandPacket));
    if (pkt.magic[0] != 'F' || pkt.magic[1] != 'R' ||
        pkt.magic[2] != '3' || pkt.magic[3] != 'F') {
        return false;
    }
    if (pkt.msg_type != 2U ||
        pkt.requested_mode > static_cast<uint8_t>(FrankaRobotMode::AutomaticErrorRecovery)) {
        return false;
    }
    const uint32_t expected_crc = compute_crc32(&pkt, offsetof(FrankaFciCommandPacket, crc32));
    if (pkt.crc32 != expected_crc) {
        return false;
    }
    out_pkt = pkt;
    return true;
}

// ============================================================================
// FrankaFciUdpDriver
// ============================================================================

FrankaFciUdpDriver::FrankaFciUdpDriver(FrankaFciUdpConfig cfg)
    : cfg_(std::move(cfg))
    , robot_model_(SerialRobotModel::make_7dof_surgical_arm())
{
    if (cfg_.nominal_rate_hz == 0U) {
        cfg_.nominal_rate_hz = 1000U;
    }
}

FrankaFciUdpDriver::~FrankaFciUdpDriver() {
    disconnect();
}

bool FrankaFciUdpDriver::load_optional_shim() {
    if (cfg_.libfranka_shim_path.empty()) {
        return true;
    }

    shim_handle_ = ::dlopen(cfg_.libfranka_shim_path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (shim_handle_ == nullptr) {
        const char* err = ::dlerror();
        last_error_ = err ? err : "dlopen failed for libfranka shim";
        return !cfg_.require_shim;
    }

    FrankaCShimApi api{};
    const bool ok =
        resolve_shim_symbol(shim_handle_, "sc_franka_create", api.create) &&
        resolve_shim_symbol(shim_handle_, "sc_franka_destroy", api.destroy) &&
        resolve_shim_symbol(shim_handle_, "sc_franka_connect", api.connect) &&
        resolve_shim_symbol(shim_handle_, "sc_franka_disconnect", api.disconnect) &&
        resolve_shim_symbol(shim_handle_, "sc_franka_enable_servo", api.enable_servo) &&
        resolve_shim_symbol(shim_handle_, "sc_franka_quick_stop", api.quick_stop) &&
        resolve_shim_symbol(shim_handle_, "sc_franka_error_recovery", api.error_recovery) &&
        resolve_shim_symbol(shim_handle_, "sc_franka_poll_state", api.poll_state) &&
        resolve_shim_symbol(shim_handle_, "sc_franka_send_command", api.send_command);

    if (!ok) {
        last_error_ = "Missing required sc_franka_* symbols in libfranka shim";
        ::dlclose(shim_handle_);
        shim_handle_ = nullptr;
        return !cfg_.require_shim;
    }

    shim_ctx_ = api.create(cfg_.raw_json_config.c_str());
    if (shim_ctx_ == nullptr || !api.connect(shim_ctx_)) {
        last_error_ = "sc_franka_connect failed";
        if (shim_ctx_ != nullptr) {
            api.destroy(shim_ctx_);
            shim_ctx_ = nullptr;
        }
        ::dlclose(shim_handle_);
        shim_handle_ = nullptr;
        return !cfg_.require_shim;
    }

    shim_api_ = api;
    shim_active_ = true;
    return true;
}

void FrankaFciUdpDriver::unload_shim() noexcept {
    if (shim_active_) {
        if (shim_ctx_ != nullptr) {
            if (shim_api_.disconnect != nullptr) {
                shim_api_.disconnect(shim_ctx_);
            }
            if (shim_api_.destroy != nullptr) {
                shim_api_.destroy(shim_ctx_);
            }
            shim_ctx_ = nullptr;
        }
        shim_api_ = FrankaCShimApi{};
        shim_active_ = false;
    }
    if (shim_handle_ != nullptr) {
        (void)::dlclose(shim_handle_);
        shim_handle_ = nullptr;
    }
}

bool FrankaFciUdpDriver::connect() {
    if (is_connected()) {
        return true;
    }

    last_error_.clear();
    if (!load_optional_shim()) {
        return false;
    }

    // Pre-allocate all hot-path buffers and ring buffer in connect().
    rx_scratch_.assign(kUdpScratchBytes, 0U);
    tx_scratch_.assign(kUdpScratchBytes, 0U);
    fk_q_scratch_.assign(MAX_ROBOT_ARM_DOF, 0.0f);
    if (!rx_ring_) {
        rx_ring_ = std::make_unique<SurgicalCore::HAL::LockFreeRingBuffer<RobotArmState, kStateRingCapacity>>();
    } else {
        rx_ring_->reset();
    }

    if (shim_active_) {
        connected_.store(true, std::memory_order_release);
        faulted_.store(false, std::memory_order_release);
        reflex_latched_.store(false, std::memory_order_release);
        quick_stopped_.store(false, std::memory_order_release);
        robot_mode_.store(FrankaRobotMode::Idle, std::memory_order_release);
        return true;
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
        last_error_ = "Failed to bind Franka FCI UDP socket";
        unload_shim();
        return false;
    }

    bound_port_.store(bound, std::memory_order_release);
    connected_.store(true, std::memory_order_release);
    faulted_.store(false, std::memory_order_release);
    reflex_latched_.store(false, std::memory_order_release);
    quick_stopped_.store(false, std::memory_order_release);
    robot_mode_.store(FrankaRobotMode::Idle, std::memory_order_release);

    last_rx_seq_ = 0ULL;
    tx_seq_ = 0ULL;
    has_valid_state_ = false;
    safety_hold_latched_ = false;
    hold_q_rad_.fill(0.0f);
    last_state_ = RobotArmState{};

    if (remote_endpoint_valid_ && cfg_.remote_port != 0U) {
        const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};
        const std::array<float, 16> eye{
            1.0f, 0.0f, 0.0f, 0.0f,
            0.0f, 1.0f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f, 0.0f,
            0.0f, 0.0f, 0.0f, 1.0f
        };
        (void)send_command_packet(
            FrankaRobotMode::Idle,
            RobotControlMode::HoldPosition,
            0U,
            zeros,
            zeros,
            zeros,
            eye,
            Detail::monotonic_steady_ns());

        if (cfg_.connect_wait_ms > 0U) {
            const uint64_t deadline_ns = Detail::monotonic_steady_ns() +
                                         static_cast<uint64_t>(cfg_.connect_wait_ms) * 1'000'000ULL;
            RobotArmState st{};
            while (Detail::monotonic_steady_ns() < deadline_ns) {
                if (poll_state(st)) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
        }
    }

    return true;
}

void FrankaFciUdpDriver::disconnect() {
    connected_.store(false, std::memory_order_release);
    robot_mode_.store(FrankaRobotMode::Other, std::memory_order_release);
    bound_port_.store(0U, std::memory_order_release);
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    unload_shim();
    if (rx_ring_) {
        rx_ring_->reset();
    }
    has_valid_state_ = false;
    safety_hold_latched_ = false;
}

bool FrankaFciUdpDriver::enable_servo() {
    if (!is_connected() || is_faulted()) {
        return false;
    }
    if (shim_active_) {
        return shim_api_.enable_servo(shim_ctx_);
    }

    quick_stopped_.store(false, std::memory_order_release);
    safety_hold_latched_ = false;

    const std::array<float, MAX_ROBOT_ARM_DOF> q_hold =
        has_valid_state_ ? last_state_.q_rad : hold_q_rad_;
    const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};
    const std::array<float, 16> eye = last_state_.T_base_ee;

    const uint64_t deadline_ns = Detail::monotonic_steady_ns() +
                                 static_cast<uint64_t>(std::max<uint32_t>(cfg_.handshake_timeout_ms, 50U)) * 1'000'000ULL;
    RobotArmState st{};
    while (Detail::monotonic_steady_ns() < deadline_ns) {
        (void)poll_state(st);
        if (is_faulted() || robot_mode_.load(std::memory_order_acquire) == FrankaRobotMode::UserStopped) {
            return false;
        }
        if (robot_mode_.load(std::memory_order_acquire) == FrankaRobotMode::Move) {
            return true;
        }
        (void)send_command_packet(
            FrankaRobotMode::Move,
            RobotControlMode::HoldPosition,
            FRANKA_FCI_CMD_FLAG_SAFETY_GATE,
            has_valid_state_ ? last_state_.q_rad : q_hold,
            zeros,
            zeros,
            eye,
            Detail::monotonic_steady_ns());
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    return robot_mode_.load(std::memory_order_acquire) == FrankaRobotMode::Move;
}

bool FrankaFciUdpDriver::quick_stop() {
    if (!is_connected()) {
        return false;
    }
    if (shim_active_) {
        return shim_api_.quick_stop(shim_ctx_);
    }

    quick_stopped_.store(true, std::memory_order_release);
    safety_hold_latched_ = true;
    hold_q_rad_ = has_valid_state_ ? last_state_.q_rad : hold_q_rad_;
    const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};
    (void)send_command_packet(
        FrankaRobotMode::Idle,
        RobotControlMode::HoldPosition,
        FRANKA_FCI_CMD_FLAG_QUICK_STOP,
        hold_q_rad_,
        zeros,
        zeros,
        last_state_.T_base_ee,
        Detail::monotonic_steady_ns());
    if (robot_mode_.load(std::memory_order_acquire) == FrankaRobotMode::Move) {
        robot_mode_.store(FrankaRobotMode::Idle, std::memory_order_release);
    }
    return true;
}

bool FrankaFciUdpDriver::recover_from_reflex() {
    if (!is_connected()) {
        return false;
    }
    if (shim_active_) {
        const bool ok = shim_api_.error_recovery(shim_ctx_);
        if (ok) {
            faulted_.store(false, std::memory_order_release);
            reflex_latched_.store(false, std::memory_order_release);
        }
        return ok;
    }

    const std::array<float, MAX_ROBOT_ARM_DOF> q_hold =
        has_valid_state_ ? last_state_.q_rad : hold_q_rad_;
    const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};

    // Send recovery request and poll until peer exits Reflex back to Idle
    const uint64_t deadline_ns = Detail::monotonic_steady_ns() +
                                 static_cast<uint64_t>(std::max<uint32_t>(cfg_.handshake_timeout_ms, 50U)) * 1'000'000ULL;
    while (Detail::monotonic_steady_ns() < deadline_ns) {
        (void)send_command_packet(
            FrankaRobotMode::AutomaticErrorRecovery,
            RobotControlMode::HoldPosition,
            FRANKA_FCI_CMD_FLAG_ERROR_RECOVERY,
            q_hold,
            zeros,
            zeros,
            last_state_.T_base_ee,
            Detail::monotonic_steady_ns());

        (void)drain_socket_nonblocking();
        if (rx_ring_) {
            while (const RobotArmState* item = rx_ring_->peek()) {
                last_state_ = *item;
                rx_ring_->consume();
                has_valid_state_ = true;
            }
        }
        const auto mode = robot_mode_.load(std::memory_order_acquire);
        if (mode == FrankaRobotMode::Idle || mode == FrankaRobotMode::Move) {
            reflex_latched_.store(false, std::memory_order_release);
            faulted_.store(false, std::memory_order_release);
            quick_stopped_.store(false, std::memory_order_release);
            last_state_.is_faulted = false;
            last_state_.reflex_or_estop_active = false;
            return true;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    return false;
}

uint32_t FrankaFciUdpDriver::drain_socket_nonblocking() noexcept {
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

        FrankaFciStatePacket pkt{};
        if (!FrankaFciWireCodec::decode_state(rx_scratch_.data(), static_cast<size_t>(n), pkt)) {
            bad_packets_received_.fetch_add(1U, std::memory_order_relaxed);
            continue;
        }
        if (pkt.seq_id == 0ULL || pkt.seq_id <= last_rx_seq_) {
            continue;
        }
        last_rx_seq_ = pkt.seq_id;
        packets_received_.fetch_add(1U, std::memory_order_relaxed);

        const auto mode = static_cast<FrankaRobotMode>(pkt.robot_mode);
        robot_mode_.store(mode, std::memory_order_release);

        if (mode == FrankaRobotMode::Reflex) {
            reflex_latched_.store(true, std::memory_order_release);
            faulted_.store(true, std::memory_order_release);
        }

        const bool latched_fault = is_faulted();
        const bool user_stopped = (mode == FrankaRobotMode::UserStopped);

        RobotArmState st{};
        st.hw_timestamp_ns = (pkt.hw_timestamp_ns != 0ULL) ? pkt.hw_timestamp_ns : Detail::monotonic_steady_ns();
        st.seq_id = pkt.seq_id;
        st.dof = MAX_ROBOT_ARM_DOF;
        st.is_faulted = latched_fault;
        st.reflex_or_estop_active = latched_fault || user_stopped;
        st.is_ready = !latched_fault && !user_stopped &&
                      ((pkt.flags & FRANKA_FCI_STATE_FLAG_READY) != 0U ||
                       mode == FrankaRobotMode::Idle ||
                       mode == FrankaRobotMode::Move);
        st.operating_state = map_franka_mode_to_operating_state(mode, latched_fault, st.is_ready);
        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            st.q_rad[i] = static_cast<float>(pkt.q[i]);
            st.dq_rad_s[i] = static_cast<float>(pkt.dq[i]);
            st.tau_nm[i] = static_cast<float>(pkt.tau_J[i]);
        }
        if (!col_major_meters_to_row_major_mm(pkt.O_T_EE, st.T_base_ee)) {
            Detail::compute_7dof_fk_row_major_mm(robot_model_, st.q_rad, fk_q_scratch_, st.T_base_ee);
        }
        for (size_t i = 0; i < 6; ++i) {
            st.external_wrench_6d[i] = static_cast<float>(pkt.O_F_ext_hat_K[i]);
        }
        st.tracking_quality = (latched_fault || user_stopped) ? 0.0f : 1.0f;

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

bool FrankaFciUdpDriver::poll_state(RobotArmState& out_state) noexcept {
    if (!is_connected()) {
        return false;
    }
    if (shim_active_) {
        const bool ok = shim_api_.poll_state(shim_ctx_, &out_state);
        if (ok) {
            if (out_state.is_faulted || out_state.reflex_or_estop_active) {
                reflex_latched_.store(true, std::memory_order_release);
                faulted_.store(true, std::memory_order_release);
            }
            last_state_ = out_state;
            has_valid_state_ = true;
        }
        return ok;
    }
    if (!rx_ring_) {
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

bool FrankaFciUdpDriver::send_command_packet(
    FrankaRobotMode requested_mode,
    RobotControlMode control_mode,
    uint8_t flags,
    const std::array<float, MAX_ROBOT_ARM_DOF>& q_d,
    const std::array<float, MAX_ROBOT_ARM_DOF>& dq_d,
    const std::array<float, MAX_ROBOT_ARM_DOF>& tau_J_d,
    const std::array<float, 16>& T_target_row_major_mm,
    uint64_t timestamp_ns) noexcept
{
    if (sock_fd_ < 0 || !remote_endpoint_valid_ || tx_scratch_.size() < sizeof(FrankaFciCommandPacket)) {
        return false;
    }

    FrankaFciCommandPacket pkt{};
    pkt.requested_mode = static_cast<uint8_t>(requested_mode);
    pkt.control_mode = static_cast<uint8_t>(control_mode);
    pkt.flags = flags;
    pkt.seq_id = ++tx_seq_;
    pkt.command_timestamp_ns = (timestamp_ns != 0ULL) ? timestamp_ns : Detail::monotonic_steady_ns();
    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        pkt.q_d[i] = static_cast<double>(q_d[i]);
        pkt.dq_d[i] = static_cast<double>(dq_d[i]);
        pkt.tau_J_d[i] = static_cast<double>(tau_J_d[i]);
    }
    row_major_mm_to_col_major_meters(T_target_row_major_mm, pkt.O_T_EE_d);

    size_t wire_len = 0U;
    if (!FrankaFciWireCodec::encode_command(pkt, tx_scratch_.data(), tx_scratch_.size(), wire_len)) {
        return false;
    }
    const sockaddr_in dst = Detail::load_sockaddr(remote_addr_storage_);
    if (!Detail::send_udp_datagram(sock_fd_, dst, tx_scratch_.data(), wire_len)) {
        return false;
    }
    commands_sent_.fetch_add(1U, std::memory_order_relaxed);
    return true;
}

bool FrankaFciUdpDriver::send_command(const RobotArmCommand& cmd) noexcept {
    if (!is_connected()) {
        return false;
    }
    if (is_faulted()) {
        // Reflex fault veto: force safe zero-torque Idle command to hardware if possible, but return false.
        if (!shim_active_ && sock_fd_ >= 0 && remote_endpoint_valid_) {
            const std::array<float, MAX_ROBOT_ARM_DOF> q_hold =
                has_valid_state_ ? last_state_.q_rad : hold_q_rad_;
            const std::array<float, MAX_ROBOT_ARM_DOF> zeros{};
            (void)send_command_packet(
                FrankaRobotMode::Idle,
                RobotControlMode::HoldPosition,
                0U,
                q_hold,
                zeros,
                zeros,
                last_state_.T_base_ee,
                Detail::monotonic_steady_ns());
        }
        return false;
    }

    if (shim_active_) {
        return shim_api_.send_command(shim_ctx_, &cmd);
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
                                  ? FRANKA_FCI_CMD_FLAG_QUICK_STOP
                                  : 0U;
        return send_command_packet(
            FrankaRobotMode::Idle,
            RobotControlMode::HoldPosition,
            flags,
            hold_q_rad_,
            zeros,
            zeros,
            last_state_.T_base_ee,
            ts);
    }

    safety_hold_latched_ = false;
    const auto mode = robot_mode_.load(std::memory_order_acquire);
    if (mode == FrankaRobotMode::UserStopped || mode == FrankaRobotMode::Other) {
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
        FrankaRobotMode::Move,
        effective_mode,
        FRANKA_FCI_CMD_FLAG_SAFETY_GATE,
        q_tgt,
        dq_tgt,
        tau_tgt,
        cmd.T_target_base_ee,
        ts);
}

// ============================================================================
// SimulatedFrankaFciPeer
// ============================================================================

SimulatedFrankaFciPeer::SimulatedFrankaFciPeer()
    : SimulatedFrankaFciPeer(Config{}) {}

SimulatedFrankaFciPeer::SimulatedFrankaFciPeer(Config cfg)
    : cfg_(std::move(cfg))
    , rate_hz_(std::clamp<uint32_t>(cfg_.rate_hz, 200U, 2000U))
    , robot_model_(SerialRobotModel::make_7dof_surgical_arm())
    , fk_q_scratch_(MAX_ROBOT_ARM_DOF, 0.0f)
    , rx_buf_(kUdpScratchBytes, 0U)
    , tx_buf_(kUdpScratchBytes, 0U)
{
    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        q_[i] = static_cast<double>(cfg_.initial_q_rad[i]);
        q_d_[i] = q_[i];
    }
}

SimulatedFrankaFciPeer::~SimulatedFrankaFciPeer() {
    stop();
}

bool SimulatedFrankaFciPeer::start() {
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
        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            q_[i] = static_cast<double>(cfg_.initial_q_rad[i]);
            q_d_[i] = q_[i];
        }
        dq_.fill(0.0);
        tau_J_.fill(0.0);
        ext_wrench_.fill(0.0);
        dq_d_.fill(0.0);
        tau_J_d_.fill(0.0);
        has_client_ = false;
        last_cmd_seq_ = 0ULL;
        tx_seq_ = 0ULL;
        motion_frozen_ = true;
        active_mode_ = RobotControlMode::HoldPosition;
    }
    reflex_fault_active_.store(false, std::memory_order_release);
    user_stopped_active_.store(false, std::memory_order_release);
    robot_mode_.store(FrankaRobotMode::Idle, std::memory_order_release);
    bound_port_.store(port, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    worker_ = std::thread(&SimulatedFrankaFciPeer::worker_loop, this);
    return true;
}

void SimulatedFrankaFciPeer::stop() {
    running_.store(false, std::memory_order_release);
    if (worker_.joinable()) {
        worker_.join();
    }
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    bound_port_.store(0U, std::memory_order_release);
    robot_mode_.store(FrankaRobotMode::Other, std::memory_order_release);
}

std::array<float, MAX_ROBOT_ARM_DOF> SimulatedFrankaFciPeer::current_q_rad() const noexcept {
    std::lock_guard<std::mutex> lk(state_mutex_);
    std::array<float, MAX_ROBOT_ARM_DOF> out{};
    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        out[i] = static_cast<float>(q_[i]);
    }
    return out;
}

void SimulatedFrankaFciPeer::inject_reflex_fault(bool active) noexcept {
    reflex_fault_active_.store(active, std::memory_order_release);
    if (active) {
        robot_mode_.store(FrankaRobotMode::Reflex, std::memory_order_release);
    }
}

void SimulatedFrankaFciPeer::inject_user_stopped(bool active) noexcept {
    user_stopped_active_.store(active, std::memory_order_release);
    if (active) {
        robot_mode_.store(FrankaRobotMode::UserStopped, std::memory_order_release);
    }
}

void SimulatedFrankaFciPeer::inject_external_wrench(
    const std::array<double, 6>& wrench_6d) noexcept
{
    std::lock_guard<std::mutex> lk(state_mutex_);
    ext_wrench_ = wrench_6d;
}

void SimulatedFrankaFciPeer::worker_loop() {
    const auto cycle = std::chrono::microseconds(1'000'000U / rate_hz_);
    while (running_.load(std::memory_order_acquire)) {
        step_once();
        std::this_thread::sleep_for(cycle);
    }
}

void SimulatedFrankaFciPeer::step_once() {
    if (sock_fd_ < 0) {
        return;
    }

    const auto links = robot_model_.links();
    std::lock_guard<std::mutex> lk(state_mutex_);

    // 1. Drain FCI command packets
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

        FrankaFciCommandPacket cmd{};
        if (!FrankaFciWireCodec::decode_command(rx_buf_.data(), static_cast<size_t>(n), cmd)) {
            continue;
        }
        Detail::store_sockaddr(client_addr_storage_, src_addr);
        has_client_ = true;
        if (cmd.seq_id <= last_cmd_seq_ && last_cmd_seq_ != 0ULL) {
            continue;
        }
        last_cmd_seq_ = cmd.seq_id;
        rx_commands_.fetch_add(1U, std::memory_order_relaxed);

        const bool safety_gate = (cmd.flags & FRANKA_FCI_CMD_FLAG_SAFETY_GATE) != 0U;
        const bool quick_stop = (cmd.flags & FRANKA_FCI_CMD_FLAG_QUICK_STOP) != 0U;
        const bool recovery = (cmd.flags & FRANKA_FCI_CMD_FLAG_ERROR_RECOVERY) != 0U;
        last_rx_safety_gate_.store(safety_gate, std::memory_order_release);

        if (recovery && !reflex_fault_active_.load(std::memory_order_acquire) &&
            !user_stopped_active_.load(std::memory_order_acquire)) {
            robot_mode_.store(FrankaRobotMode::Idle, std::memory_order_release);
            motion_frozen_ = true;
            continue;
        }

        if (reflex_fault_active_.load(std::memory_order_acquire)) {
            robot_mode_.store(FrankaRobotMode::Reflex, std::memory_order_release);
            motion_frozen_ = true;
            continue;
        }
        if (user_stopped_active_.load(std::memory_order_acquire)) {
            robot_mode_.store(FrankaRobotMode::UserStopped, std::memory_order_release);
            motion_frozen_ = true;
            continue;
        }

        const auto req_mode = static_cast<FrankaRobotMode>(cmd.requested_mode);
        if (quick_stop || !safety_gate || req_mode == FrankaRobotMode::Idle) {
            motion_frozen_ = true;
            q_d_ = q_;
            dq_d_.fill(0.0);
            tau_J_d_.fill(0.0);
            active_mode_ = RobotControlMode::HoldPosition;
            robot_mode_.store(FrankaRobotMode::Idle, std::memory_order_release);
        } else if (req_mode == FrankaRobotMode::Move) {
            robot_mode_.store(FrankaRobotMode::Move, std::memory_order_release);
            active_mode_ = static_cast<RobotControlMode>(cmd.control_mode);
            motion_frozen_ = (active_mode_ == RobotControlMode::HoldPosition);
            for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
                q_d_[i] = std::clamp(
                    cmd.q_d[i],
                    static_cast<double>(links[i].min_q_rad),
                    static_cast<double>(links[i].max_q_rad));
                dq_d_[i] = cmd.dq_d[i];
                tau_J_d_[i] = cmd.tau_J_d[i];
            }
        }
    }

    // 2. Enforce fault modes and deterministic 1 kHz joint kinematics
    FrankaRobotMode cur_mode = robot_mode_.load(std::memory_order_acquire);
    if (reflex_fault_active_.load(std::memory_order_acquire)) {
        cur_mode = FrankaRobotMode::Reflex;
        robot_mode_.store(cur_mode, std::memory_order_release);
        motion_frozen_ = true;
    } else if (user_stopped_active_.load(std::memory_order_acquire)) {
        cur_mode = FrankaRobotMode::UserStopped;
        robot_mode_.store(cur_mode, std::memory_order_release);
        motion_frozen_ = true;
    }

    const double dt_s = 1.0 / static_cast<double>(rate_hz_);
    constexpr double kMaxJointRate = 4.5;
    constexpr double kPosGain = 22.0;

    if (motion_frozen_ || cur_mode != FrankaRobotMode::Move ||
        !last_rx_safety_gate_.load(std::memory_order_acquire)) {
        dq_.fill(0.0);
        tau_J_.fill(0.0);
    } else {
        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            double vel = 0.0;
            if (active_mode_ == RobotControlMode::JointVelocity) {
                vel = std::clamp(dq_d_[i], -kMaxJointRate, kMaxJointRate);
            } else if (active_mode_ == RobotControlMode::JointTorque) {
                vel = std::clamp(tau_J_d_[i] * 0.1, -kMaxJointRate, kMaxJointRate);
            } else {
                vel = std::clamp((q_d_[i] - q_[i]) * kPosGain, -kMaxJointRate, kMaxJointRate);
            }
            const double next_q = std::clamp(
                q_[i] + vel * dt_s,
                static_cast<double>(links[i].min_q_rad),
                static_cast<double>(links[i].max_q_rad));
            dq_[i] = (next_q - q_[i]) / dt_s;
            q_[i] = next_q;
            tau_J_[i] = tau_J_d_[i] + 0.4 * dq_[i];
        }
    }

    // 3. Transmit cyclic 1 kHz FCI state packet unless simulating >50 ms dropout
    if (!has_client_ || dropout_active_.load(std::memory_order_acquire)) {
        return;
    }

    std::array<float, MAX_ROBOT_ARM_DOF> q_f{};
    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        q_f[i] = static_cast<float>(q_[i]);
    }
    std::array<float, 16> T_row_mm{};
    Detail::compute_7dof_fk_row_major_mm(robot_model_, q_f, fk_q_scratch_, T_row_mm);

    FrankaFciStatePacket st{};
    st.robot_mode = static_cast<uint8_t>(cur_mode);
    st.control_mode = static_cast<uint8_t>(active_mode_);
    uint8_t flags = 0U;
    if (last_rx_safety_gate_.load(std::memory_order_acquire)) {
        flags |= FRANKA_FCI_STATE_FLAG_SAFETY_GATE_ECHO;
    }
    if (motion_frozen_) {
        flags |= FRANKA_FCI_STATE_FLAG_MOTION_FROZEN;
    }
    if (cur_mode == FrankaRobotMode::Idle || cur_mode == FrankaRobotMode::Move) {
        flags |= FRANKA_FCI_STATE_FLAG_READY;
    }
    st.flags = flags;
    st.seq_id = ++tx_seq_;
    st.hw_timestamp_ns = Detail::monotonic_steady_ns();
    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        st.q[i] = q_[i];
        st.dq[i] = dq_[i];
        st.tau_J[i] = tau_J_[i];
    }
    row_major_mm_to_col_major_meters(T_row_mm, st.O_T_EE);
    for (size_t i = 0; i < 6; ++i) {
        st.O_F_ext_hat_K[i] = ext_wrench_[i];
    }

    size_t wire_len = 0U;
    if (FrankaFciWireCodec::encode_state(st, tx_buf_.data(), tx_buf_.size(), wire_len)) {
        const sockaddr_in dst = Detail::load_sockaddr(client_addr_storage_);
        if (Detail::send_udp_datagram(sock_fd_, dst, tx_buf_.data(), wire_len)) {
            tx_states_.fetch_add(1U, std::memory_order_relaxed);
        }
    }
}

// ============================================================================
// Factory
// ============================================================================

std::shared_ptr<FrankaFciUdpDriver> create_franka_fci_from_json(const std::string& json_config) {
    SurgicalCore::HAL::JsonConfigParser p(json_config);
    FrankaFciUdpConfig cfg{};
    cfg.local_bind_ipv4 = p.get_string("local_bind_ipv4", p.get_string("bind_ipv4", cfg.local_bind_ipv4));
    const uint64_t local_port = p.get_uint("local_bind_port", p.get_uint("bind_port", cfg.local_bind_port));
    cfg.local_bind_port = static_cast<uint16_t>(local_port);
    cfg.remote_ipv4 = p.get_string("remote_ipv4", cfg.remote_ipv4);
    cfg.remote_port = static_cast<uint16_t>(p.get_uint("remote_port", cfg.remote_port));
    cfg.nominal_rate_hz = static_cast<uint32_t>(p.get_uint("nominal_rate_hz", cfg.nominal_rate_hz));
    cfg.handshake_timeout_ms = static_cast<uint32_t>(p.get_uint("handshake_timeout_ms", cfg.handshake_timeout_ms));
    cfg.connect_wait_ms = static_cast<uint32_t>(p.get_uint("connect_wait_ms", cfg.connect_wait_ms));
    cfg.libfranka_shim_path = p.get_string("libfranka_shim_path", p.get_string("shim_path", cfg.libfranka_shim_path));
    cfg.require_shim = p.get_bool("require_shim", cfg.require_shim);
    cfg.raw_json_config = json_config;

    auto drv = std::make_shared<FrankaFciUdpDriver>(cfg);
    if (p.get_bool("auto_connect", false)) {
        (void)drv->connect();
    }
    return drv;
}

} // namespace SurgicalCore::Robotics
