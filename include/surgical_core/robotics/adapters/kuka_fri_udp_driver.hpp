#pragma once

#include "surgical_core/robotics/robot_arm_driver_interface.hpp"
#include "surgical_core/robotics/robot_virtual_fixture_controller.hpp"
#include "hal/virtual/lockfree_ring_buffer.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace SurgicalCore::Robotics {

enum class KukaFriSessionState : uint8_t {
    IDLE              = 0,
    MONITORING_WAIT   = 1,
    MONITORING_READY  = 2,
    COMMANDING_WAIT   = 3,
    COMMANDING_ACTIVE = 4
};

inline constexpr uint8_t KUKA_FRI_STATE_FLAG_READY       = 1U << 0U;
inline constexpr uint8_t KUKA_FRI_STATE_FLAG_FAULTED     = 1U << 1U;
inline constexpr uint8_t KUKA_FRI_STATE_FLAG_SAFETY_STOP = 1U << 2U;
inline constexpr uint8_t KUKA_FRI_STATE_FLAG_HOLD_ACTIVE = 1U << 3U;

inline constexpr uint8_t KUKA_FRI_CMD_FLAG_SAFETY_GATE   = 1U << 0U;
inline constexpr uint8_t KUKA_FRI_CMD_FLAG_QUICK_STOP    = 1U << 1U;
inline constexpr uint8_t KUKA_FRI_CMD_FLAG_FAULT_RESET   = 1U << 2U;

#pragma pack(push, 1)
struct KukaFriStatePacket {
    char     magic[4]{'K', 'F', 'R', 'I'};
    uint8_t  msg_type{1};
    uint8_t  session_state{0};
    uint8_t  control_mode{0};
    uint8_t  flags{0};
    uint16_t pacing_ms{2};
    uint16_t reserved{0};
    uint64_t seq_id{0};
    uint64_t hw_timestamp_ns{0};
    float    q_rad[MAX_ROBOT_ARM_DOF]{};
    float    dq_rad_s[MAX_ROBOT_ARM_DOF]{};
    float    tau_nm[MAX_ROBOT_ARM_DOF]{};
    float    tau_ext_nm[MAX_ROBOT_ARM_DOF]{};
    float    tracking_quality{1.0f};
    uint32_t crc32{0};
};

struct KukaFriCommandPacket {
    char     magic[4]{'K', 'F', 'R', 'I'};
    uint8_t  msg_type{2};
    uint8_t  requested_session_state{0};
    uint8_t  control_mode{0};
    uint8_t  flags{0};
    uint16_t pacing_ms{2};
    uint16_t reserved{0};
    uint64_t seq_id{0};
    uint64_t command_timestamp_ns{0};
    float    q_target_rad[MAX_ROBOT_ARM_DOF]{};
    float    dq_target_rad_s[MAX_ROBOT_ARM_DOF]{};
    float    tau_ff_nm[MAX_ROBOT_ARM_DOF]{};
    uint32_t crc32{0};
};
#pragma pack(pop)

static_assert(sizeof(KukaFriStatePacket) == 148, "KukaFriStatePacket wire size must be 148 bytes");
static_assert(sizeof(KukaFriCommandPacket) == 116, "KukaFriCommandPacket wire size must be 116 bytes");

class KukaFriWireCodec {
public:
    [[nodiscard]] static uint32_t compute_crc32(const void* data, size_t len) noexcept;

    static bool encode_state(
        KukaFriStatePacket pkt,
        uint8_t* out_buf,
        size_t max_len,
        size_t& out_len) noexcept;

    static bool decode_state(
        const uint8_t* buf,
        size_t len,
        KukaFriStatePacket& out_pkt) noexcept;

    static bool encode_command(
        KukaFriCommandPacket pkt,
        uint8_t* out_buf,
        size_t max_len,
        size_t& out_len) noexcept;

    static bool decode_command(
        const uint8_t* buf,
        size_t len,
        KukaFriCommandPacket& out_pkt) noexcept;
};

struct KukaFriUdpConfig {
    std::string local_bind_ipv4{"127.0.0.1"};
    uint16_t    local_bind_port{0};
    std::string remote_ipv4{"127.0.0.1"};
    uint16_t    remote_port{30200};
    uint16_t    pacing_ms{2};            // Valid range: 1..5 ms (200..1000 Hz)
    uint32_t    handshake_timeout_ms{250};
    uint32_t    connect_wait_ms{20};
};

/**
 * @brief 7-DoF KUKA LBR Med FRI cyclic UDP driver implementing IRobotArmDriver.
 *
 * Pre-allocates UDP scratch buffers, FK scratch vectors, and LockFreeRingBuffer in
 * `connect()` so `poll_state()` and `send_command()` perform zero heap allocations.
 */
class KukaFriUdpDriver final : public IRobotArmDriver {
public:
    static constexpr size_t kStateRingCapacity = 64;

    explicit KukaFriUdpDriver(KukaFriUdpConfig cfg = {});
    ~KukaFriUdpDriver() override;

    KukaFriUdpDriver(const KukaFriUdpDriver&) = delete;
    KukaFriUdpDriver& operator=(const KukaFriUdpDriver&) = delete;

    [[nodiscard]] std::string driver_name() const override {
        return "Kuka_LBR_Med_FRI_UDP_7DoF";
    }
    [[nodiscard]] uint8_t dof() const noexcept override { return MAX_ROBOT_ARM_DOF; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override;

    bool connect() override;
    void disconnect() override;
    bool enable_servo() override;
    bool quick_stop() override;

    [[nodiscard]] bool is_connected() const noexcept override {
        return connected_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool is_faulted() const noexcept override {
        return faulted_.load(std::memory_order_acquire);
    }

    bool poll_state(RobotArmState& out_state) noexcept override;
    bool send_command(const RobotArmCommand& cmd) noexcept override;

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] KukaFriSessionState session_state() const noexcept {
        return session_state_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint16_t pacing_ms() const noexcept { return pacing_ms_; }
    [[nodiscard]] uint64_t bad_packets_received() const noexcept {
        return bad_packets_received_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t packets_received() const noexcept {
        return packets_received_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t commands_sent() const noexcept {
        return commands_sent_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] const std::array<float, MAX_ROBOT_ARM_DOF>& last_tau_ext_nm() const noexcept {
        return last_tau_ext_nm_;
    }

private:
    uint32_t drain_socket_nonblocking() noexcept;
    bool send_command_packet(
        KukaFriSessionState requested_session,
        RobotControlMode mode,
        uint8_t flags,
        const std::array<float, MAX_ROBOT_ARM_DOF>& q_target,
        const std::array<float, MAX_ROBOT_ARM_DOF>& dq_target,
        const std::array<float, MAX_ROBOT_ARM_DOF>& tau_ff,
        uint64_t timestamp_ns) noexcept;

    KukaFriUdpConfig cfg_;
    uint16_t pacing_ms_{2};
    SerialRobotModel robot_model_;

    int sock_fd_{-1};
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<bool> connected_{false};
    std::atomic<bool> faulted_{false};
    std::atomic<bool> quick_stopped_{false};
    std::atomic<KukaFriSessionState> session_state_{KukaFriSessionState::IDLE};

    uint64_t remote_addr_storage_[4]{}; // opaque sockaddr_in storage to keep header OS-clean
    bool remote_endpoint_valid_{false};

    std::vector<uint8_t> rx_scratch_{};
    std::vector<uint8_t> tx_scratch_{};
    std::vector<float> fk_q_scratch_{};
    std::unique_ptr<SurgicalCore::HAL::LockFreeRingBuffer<RobotArmState, kStateRingCapacity>> rx_ring_{};

    uint64_t last_rx_seq_{0};
    uint64_t tx_seq_{0};
    bool has_valid_state_{false};
    bool safety_hold_latched_{false};
    std::array<float, MAX_ROBOT_ARM_DOF> hold_q_rad_{};
    std::array<float, MAX_ROBOT_ARM_DOF> last_tau_ext_nm_{};
    RobotArmState last_state_{};

    std::atomic<uint64_t> packets_received_{0};
    std::atomic<uint64_t> bad_packets_received_{0};
    std::atomic<uint64_t> commands_sent_{0};
};

/**
 * @brief Deterministic 7-DoF KUKA LBR Med FRI UDP kinematic twin on 127.0.0.1.
 */
class SimulatedKukaFriPeer {
public:
    struct Config {
        std::string bind_ipv4{"127.0.0.1"};
        uint16_t    bind_port{0};
        uint16_t    pacing_ms{2};
        std::array<float, MAX_ROBOT_ARM_DOF> initial_q_rad{};
    };

    SimulatedKukaFriPeer();
    explicit SimulatedKukaFriPeer(Config cfg);
    ~SimulatedKukaFriPeer();

    SimulatedKukaFriPeer(const SimulatedKukaFriPeer&) = delete;
    SimulatedKukaFriPeer& operator=(const SimulatedKukaFriPeer&) = delete;

    bool start();
    void stop();
    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }

    /// Executes one deterministic RX-drain, kinematic integration, and state-TX cycle.
    void step_once();

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] KukaFriSessionState session_state() const noexcept {
        return session_state_.load(std::memory_order_acquire);
    }
    [[nodiscard]] std::array<float, MAX_ROBOT_ARM_DOF> current_q_rad() const noexcept;
    [[nodiscard]] uint64_t rx_command_count() const noexcept {
        return rx_commands_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t tx_state_count() const noexcept {
        return tx_states_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] bool last_rx_safety_gate() const noexcept {
        return last_rx_safety_gate_.load(std::memory_order_acquire);
    }

    void set_dropout(bool paused) noexcept {
        dropout_active_.store(paused, std::memory_order_release);
    }
    void inject_fault(bool faulted) noexcept {
        fault_injected_.store(faulted, std::memory_order_release);
    }
    void inject_external_torque(const std::array<float, MAX_ROBOT_ARM_DOF>& tau_ext_nm) noexcept;

private:
    void worker_loop();

    Config cfg_;
    uint16_t pacing_ms_{2};
    int sock_fd_{-1};
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<bool> running_{false};
    std::thread worker_{};

    std::atomic<KukaFriSessionState> session_state_{KukaFriSessionState::IDLE};
    std::atomic<bool> dropout_active_{false};
    std::atomic<bool> fault_injected_{false};
    std::atomic<bool> last_rx_safety_gate_{false};
    std::atomic<uint64_t> rx_commands_{0};
    std::atomic<uint64_t> tx_states_{0};

    mutable std::mutex state_mutex_{};
    bool has_client_{false};
    uint64_t client_addr_storage_[4]{};
    uint64_t last_cmd_seq_{0};
    uint64_t tx_seq_{0};
    uint32_t monitor_wait_ticks_{0};
    uint32_t command_wait_ticks_{0};
    RobotControlMode active_mode_{RobotControlMode::HoldPosition};
    bool hold_active_{true};
    std::array<float, MAX_ROBOT_ARM_DOF> q_rad_{};
    std::array<float, MAX_ROBOT_ARM_DOF> dq_rad_s_{};
    std::array<float, MAX_ROBOT_ARM_DOF> tau_nm_{};
    std::array<float, MAX_ROBOT_ARM_DOF> tau_ext_nm_{};
    std::array<float, MAX_ROBOT_ARM_DOF> q_target_rad_{};
    std::array<float, MAX_ROBOT_ARM_DOF> dq_target_rad_s_{};
    std::array<float, MAX_ROBOT_ARM_DOF> tau_ff_nm_{};
    std::vector<uint8_t> rx_buf_{};
    std::vector<uint8_t> tx_buf_{};
};

[[nodiscard]] std::shared_ptr<KukaFriUdpDriver> create_kuka_fri_from_json(
    const std::string& json_config);

} // namespace SurgicalCore::Robotics
