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

enum class FrankaRobotMode : uint8_t {
    Other                  = 0,
    Idle                   = 1,
    Move                   = 2,
    Guiding                = 3,
    Reflex                 = 4,
    UserStopped            = 5,
    AutomaticErrorRecovery = 6
};

inline constexpr uint8_t FRANKA_FCI_STATE_FLAG_SAFETY_GATE_ECHO = 1U << 0U;
inline constexpr uint8_t FRANKA_FCI_STATE_FLAG_MOTION_FROZEN    = 1U << 1U;
inline constexpr uint8_t FRANKA_FCI_STATE_FLAG_READY            = 1U << 2U;

inline constexpr uint8_t FRANKA_FCI_CMD_FLAG_SAFETY_GATE    = 1U << 0U;
inline constexpr uint8_t FRANKA_FCI_CMD_FLAG_QUICK_STOP     = 1U << 1U;
inline constexpr uint8_t FRANKA_FCI_CMD_FLAG_ERROR_RECOVERY = 1U << 2U;

#pragma pack(push, 1)
struct FrankaFciStatePacket {
    char     magic[4]{'F', 'R', '3', 'F'};
    uint8_t  msg_type{1};
    uint8_t  robot_mode{static_cast<uint8_t>(FrankaRobotMode::Idle)};
    uint8_t  control_mode{0};
    uint8_t  flags{0};
    uint64_t seq_id{0};
    uint64_t hw_timestamp_ns{0};
    double   q[MAX_ROBOT_ARM_DOF]{};
    double   dq[MAX_ROBOT_ARM_DOF]{};
    double   tau_J[MAX_ROBOT_ARM_DOF]{};
    double   O_T_EE[16]{};        // 4x4 column-major in meters (libfranka convention)
    double   O_F_ext_hat_K[6]{};  // [Fx, Fy, Fz (N), Tx, Ty, Tz (N*m)]
    uint32_t crc32{0};
};

struct FrankaFciCommandPacket {
    char     magic[4]{'F', 'R', '3', 'F'};
    uint8_t  msg_type{2};
    uint8_t  requested_mode{static_cast<uint8_t>(FrankaRobotMode::Idle)};
    uint8_t  control_mode{0};
    uint8_t  flags{0};
    uint64_t seq_id{0};
    uint64_t command_timestamp_ns{0};
    double   q_d[MAX_ROBOT_ARM_DOF]{};
    double   dq_d[MAX_ROBOT_ARM_DOF]{};
    double   tau_J_d[MAX_ROBOT_ARM_DOF]{};
    double   O_T_EE_d[16]{};      // 4x4 column-major in meters
    uint32_t crc32{0};
};
#pragma pack(pop)

static_assert(sizeof(FrankaFciStatePacket) == 372, "FrankaFciStatePacket wire size must be 372 bytes");
static_assert(sizeof(FrankaFciCommandPacket) == 324, "FrankaFciCommandPacket wire size must be 324 bytes");

class FrankaFciWireCodec {
public:
    [[nodiscard]] static uint32_t compute_crc32(const void* data, size_t len) noexcept;

    static bool encode_state(
        FrankaFciStatePacket pkt,
        uint8_t* out_buf,
        size_t max_len,
        size_t& out_len) noexcept;

    static bool decode_state(
        const uint8_t* buf,
        size_t len,
        FrankaFciStatePacket& out_pkt) noexcept;

    static bool encode_command(
        FrankaFciCommandPacket pkt,
        uint8_t* out_buf,
        size_t max_len,
        size_t& out_len) noexcept;

    static bool decode_command(
        const uint8_t* buf,
        size_t len,
        FrankaFciCommandPacket& out_pkt) noexcept;
};

/// Optional dynamically-loaded libfranka C-ABI shim function table (`dlopen`).
struct FrankaCShimApi {
    void* (*create)(const char* json_config){nullptr};
    void (*destroy)(void* ctx){nullptr};
    bool (*connect)(void* ctx){nullptr};
    void (*disconnect)(void* ctx){nullptr};
    bool (*enable_servo)(void* ctx){nullptr};
    bool (*quick_stop)(void* ctx){nullptr};
    bool (*error_recovery)(void* ctx){nullptr};
    bool (*poll_state)(void* ctx, RobotArmState* out_state){nullptr};
    bool (*send_command)(void* ctx, const RobotArmCommand* cmd){nullptr};
};

struct FrankaFciUdpConfig {
    std::string local_bind_ipv4{"127.0.0.1"};
    uint16_t    local_bind_port{0};
    std::string remote_ipv4{"127.0.0.1"};
    uint16_t    remote_port{1337};
    uint32_t    nominal_rate_hz{1000};
    uint32_t    handshake_timeout_ms{250};
    uint32_t    connect_wait_ms{20};
    std::string libfranka_shim_path{};
    bool        require_shim{false};
    std::string raw_json_config{"{}"};
};

/**
 * @brief 7-DoF Franka FR3 FCI 1 kHz UDP driver (+ optional dlopen C-shim).
 *
 * Enforces `Reflex` fault latching (vetoing servo enable and motion commands until
 * explicit recovery) and immediate `safety_gate == false` motion freeze.
 */
class FrankaFciUdpDriver final : public IRobotArmDriver {
public:
    static constexpr size_t kStateRingCapacity = 64;

    explicit FrankaFciUdpDriver(FrankaFciUdpConfig cfg = {});
    ~FrankaFciUdpDriver() override;

    FrankaFciUdpDriver(const FrankaFciUdpDriver&) = delete;
    FrankaFciUdpDriver& operator=(const FrankaFciUdpDriver&) = delete;

    [[nodiscard]] std::string driver_name() const override {
        return "Franka_FR3_FCI_UDP_7DoF";
    }
    [[nodiscard]] uint8_t dof() const noexcept override { return MAX_ROBOT_ARM_DOF; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override {
        return cfg_.nominal_rate_hz;
    }

    bool connect() override;
    void disconnect() override;
    bool enable_servo() override;
    bool quick_stop() override;

    /// Executes Franka automatic error recovery to clear a latched `Reflex` fault.
    bool recover_from_reflex();

    [[nodiscard]] bool is_connected() const noexcept override {
        return connected_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool is_faulted() const noexcept override {
        return faulted_.load(std::memory_order_acquire) ||
               reflex_latched_.load(std::memory_order_acquire);
    }

    bool poll_state(RobotArmState& out_state) noexcept override;
    bool send_command(const RobotArmCommand& cmd) noexcept override;

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] FrankaRobotMode robot_mode() const noexcept {
        return robot_mode_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool is_reflex_latched() const noexcept {
        return reflex_latched_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool is_shim_loaded() const noexcept {
        return shim_active_;
    }
    [[nodiscard]] const std::string& last_error() const noexcept {
        return last_error_;
    }
    [[nodiscard]] uint64_t bad_packets_received() const noexcept {
        return bad_packets_received_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t packets_received() const noexcept {
        return packets_received_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t commands_sent() const noexcept {
        return commands_sent_.load(std::memory_order_relaxed);
    }

private:
    bool load_optional_shim();
    void unload_shim() noexcept;
    uint32_t drain_socket_nonblocking() noexcept;
    bool send_command_packet(
        FrankaRobotMode requested_mode,
        RobotControlMode control_mode,
        uint8_t flags,
        const std::array<float, MAX_ROBOT_ARM_DOF>& q_d,
        const std::array<float, MAX_ROBOT_ARM_DOF>& dq_d,
        const std::array<float, MAX_ROBOT_ARM_DOF>& tau_J_d,
        const std::array<float, 16>& T_target_row_major_mm,
        uint64_t timestamp_ns) noexcept;

    FrankaFciUdpConfig cfg_;
    SerialRobotModel robot_model_;

    void* shim_handle_{nullptr};
    void* shim_ctx_{nullptr};
    FrankaCShimApi shim_api_{};
    bool shim_active_{false};
    std::string last_error_{};

    int sock_fd_{-1};
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<bool> connected_{false};
    std::atomic<bool> faulted_{false};
    std::atomic<bool> reflex_latched_{false};
    std::atomic<bool> quick_stopped_{false};
    std::atomic<FrankaRobotMode> robot_mode_{FrankaRobotMode::Other};

    uint64_t remote_addr_storage_[4]{};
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
    RobotArmState last_state_{};

    std::atomic<uint64_t> packets_received_{0};
    std::atomic<uint64_t> bad_packets_received_{0};
    std::atomic<uint64_t> commands_sent_{0};
};

/**
 * @brief Deterministic 7-DoF Franka FR3 FCI 1 kHz UDP kinematic twin on 127.0.0.1.
 */
class SimulatedFrankaFciPeer {
public:
    struct Config {
        std::string bind_ipv4{"127.0.0.1"};
        uint16_t    bind_port{0};
        uint32_t    rate_hz{1000};
        std::array<float, MAX_ROBOT_ARM_DOF> initial_q_rad{};
    };

    SimulatedFrankaFciPeer();
    explicit SimulatedFrankaFciPeer(Config cfg);
    ~SimulatedFrankaFciPeer();

    SimulatedFrankaFciPeer(const SimulatedFrankaFciPeer&) = delete;
    SimulatedFrankaFciPeer& operator=(const SimulatedFrankaFciPeer&) = delete;

    bool start();
    void stop();
    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }

    /// Executes one deterministic RX-drain, kinematic integration, and 1 kHz state-TX cycle.
    void step_once();

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return bound_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] FrankaRobotMode robot_mode() const noexcept {
        return robot_mode_.load(std::memory_order_acquire);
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
    void inject_reflex_fault(bool active) noexcept;
    void inject_user_stopped(bool active) noexcept;
    void inject_external_wrench(const std::array<double, 6>& wrench_6d) noexcept;

private:
    void worker_loop();

    Config cfg_;
    uint32_t rate_hz_{1000};
    SerialRobotModel robot_model_;
    int sock_fd_{-1};
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<bool> running_{false};
    std::thread worker_{};

    std::atomic<FrankaRobotMode> robot_mode_{FrankaRobotMode::Idle};
    std::atomic<bool> dropout_active_{false};
    std::atomic<bool> reflex_fault_active_{false};
    std::atomic<bool> user_stopped_active_{false};
    std::atomic<bool> last_rx_safety_gate_{false};
    std::atomic<uint64_t> rx_commands_{0};
    std::atomic<uint64_t> tx_states_{0};

    mutable std::mutex state_mutex_{};
    bool has_client_{false};
    uint64_t client_addr_storage_[4]{};
    uint64_t last_cmd_seq_{0};
    uint64_t tx_seq_{0};
    RobotControlMode active_mode_{RobotControlMode::HoldPosition};
    bool motion_frozen_{true};
    std::array<double, MAX_ROBOT_ARM_DOF> q_{};
    std::array<double, MAX_ROBOT_ARM_DOF> dq_{};
    std::array<double, MAX_ROBOT_ARM_DOF> tau_J_{};
    std::array<double, 6> ext_wrench_{};
    std::array<double, MAX_ROBOT_ARM_DOF> q_d_{};
    std::array<double, MAX_ROBOT_ARM_DOF> dq_d_{};
    std::array<double, MAX_ROBOT_ARM_DOF> tau_J_d_{};
    std::vector<float> fk_q_scratch_{};
    std::vector<uint8_t> rx_buf_{};
    std::vector<uint8_t> tx_buf_{};
};

[[nodiscard]] std::shared_ptr<FrankaFciUdpDriver> create_franka_fci_from_json(
    const std::string& json_config);

} // namespace SurgicalCore::Robotics
