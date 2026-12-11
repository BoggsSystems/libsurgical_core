#pragma once

#include "surgical_core/hal/sensor_driver.hpp"
#include "surgical_core/hal/telemetry_sink.hpp"
#include "surgical_core/robotics/robot_arm_driver_interface.hpp"
#include "surgical_core/robotics/robot_virtual_fixture_controller.hpp"

#if __has_include("lockfree_ring_buffer.hpp")
#include "lockfree_ring_buffer.hpp"
#else
#include "../../../src/hal/virtual/lockfree_ring_buffer.hpp"
#endif

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include <netinet/in.h>

namespace SurgicalCore::Robotics {

/// CRTK standard operating states (`crtk_msgs/OperatingState`).
enum class CrtkOperatingState : uint8_t {
    DISABLED = 0,
    ENABLED  = 1,
    PAUSED   = 2,
    FAULT    = 3
};

/// CRTK state command verbs (`state_command` topic).
enum class CrtkStateCommand : uint8_t {
    Enable     = 0,
    Disable    = 1,
    Home       = 2,
    Unhome     = 3,
    Pause      = 4,
    Resume     = 5,
    ClearFault = 6
};

/// CRTK message topic kind.
enum class CrtkMessageKind : uint8_t {
    Unknown            = 0,
    MeasuredCp         = 1,
    MeasuredJs         = 2,
    MeasuredCf         = 3,
    OperatingState     = 4,
    ServoCp            = 5,
    ServoJp            = 6,
    ServoJf            = 7,
    StateCommand       = 8,
    TelemetryTransform = 9,
    TelemetryStatus    = 10,
    TelemetryImage     = 11
};

/// Snapshot of CRTK operating state metadata.
struct CrtkOperatingStateInfo {
    CrtkOperatingState state{CrtkOperatingState::DISABLED};
    bool is_homed{false};
    bool is_busy{false};
    uint64_t seq_id{0};
    uint64_t timestamp_ns{0};
};

/// Fixed-size, zero-allocation CRTK wire/transport packet.
struct alignas(64) CrtkPacket {
    CrtkMessageKind kind{CrtkMessageKind::Unknown};
    uint64_t seq_id{0};
    uint64_t timestamp_ns{0};
    uint8_t dof{7};
    std::array<float, 16> T_matrix{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    std::array<float, MAX_ROBOT_ARM_DOF> q_rad{};
    std::array<float, MAX_ROBOT_ARM_DOF> dq_rad_s{};
    std::array<float, MAX_ROBOT_ARM_DOF> tau_nm{};
    std::array<float, 6> wrench_6d{};
    CrtkOperatingState operating_state{CrtkOperatingState::DISABLED};
    bool is_homed{false};
    bool is_busy{false};
    CrtkStateCommand state_command{CrtkStateCommand::Enable};
};

/// Abstract pluggable CRTK transport (UDP/JSON or ROS 2 rclcpp).
/// `send_packet`, `recv_packet`, and `send_raw` MUST be non-blocking and zero-allocation.
class ICrtkTransport {
public:
    virtual ~ICrtkTransport() = default;

    [[nodiscard]] virtual std::string transport_name() const = 0;
    virtual bool open() = 0;
    virtual void close() = 0;
    [[nodiscard]] virtual bool is_open() const noexcept = 0;

    virtual bool send_packet(const CrtkPacket& pkt) noexcept = 0;
    virtual bool recv_packet(CrtkPacket& out_pkt) noexcept = 0;
    virtual bool send_raw(std::string_view payload) noexcept = 0;
};

struct UdpJsonCrtkConfig {
    std::string arm_namespace{"/PSM1"};
    std::string bind_ipv4{"127.0.0.1"};
    uint16_t bind_port{0};
    std::string peer_ipv4{"127.0.0.1"};
    uint16_t peer_port{0};
    bool auto_learn_peer_port{false};
    int socket_buffer_bytes{262144};
};

/// Always-built zero-dependency non-blocking UDP/JSON CRTK transport.
class UdpJsonCrtkTransport final : public ICrtkTransport {
public:
    static constexpr size_t kMaxDatagramBytes = 2048U;

    explicit UdpJsonCrtkTransport(UdpJsonCrtkConfig config = {});
    ~UdpJsonCrtkTransport() override;

    UdpJsonCrtkTransport(const UdpJsonCrtkTransport&) = delete;
    UdpJsonCrtkTransport& operator=(const UdpJsonCrtkTransport&) = delete;

    [[nodiscard]] std::string transport_name() const override;
    bool open() override;
    void close() override;
    [[nodiscard]] bool is_open() const noexcept override { return sock_fd_ >= 0; }

    bool send_packet(const CrtkPacket& pkt) noexcept override;
    bool recv_packet(CrtkPacket& out_pkt) noexcept override;
    bool send_raw(std::string_view payload) noexcept override;

    [[nodiscard]] uint16_t bound_port() const noexcept { return bound_port_; }
    [[nodiscard]] uint16_t peer_port() const noexcept { return peer_port_.load(std::memory_order_acquire); }
    void set_peer_port(uint16_t port) noexcept;
    bool set_peer_endpoint(const std::string& ipv4, uint16_t port);

    [[nodiscard]] const std::string& arm_namespace() const noexcept { return config_.arm_namespace; }
    [[nodiscard]] uint64_t tx_packets() const noexcept { return tx_packets_.load(std::memory_order_relaxed); }
    [[nodiscard]] uint64_t rx_packets_valid() const noexcept { return rx_packets_valid_.load(std::memory_order_relaxed); }
    [[nodiscard]] uint64_t rx_packets_dropped_malformed() const noexcept {
        return rx_packets_dropped_malformed_.load(std::memory_order_relaxed);
    }

    /// Zero-allocation bounded JSON serializer and parser exposed for deterministic fuzz testing.
    [[nodiscard]] static size_t format_crtk_json(
        const CrtkPacket& pkt,
        std::string_view arm_ns,
        char* out_buf,
        size_t buf_cap) noexcept;

    [[nodiscard]] static bool parse_crtk_json(
        std::string_view json_text,
        CrtkPacket& out_pkt) noexcept;

    /// Converts between row-major 4x4 SE(3) (translation in mm) and ROS Pose (meters + xyzw quaternion).
    static void matrix_mm_to_pose_m_quat(
        const std::array<float, 16>& T_mm,
        std::array<float, 3>& out_pos_m,
        std::array<float, 4>& out_quat_xyzw) noexcept;

    [[nodiscard]] static bool pose_m_quat_to_matrix_mm(
        const std::array<float, 3>& pos_m,
        const std::array<float, 4>& quat_xyzw,
        std::array<float, 16>& out_T_mm) noexcept;

    [[nodiscard]] static const char* operating_state_to_str(CrtkOperatingState st) noexcept;
    [[nodiscard]] static bool str_to_operating_state(std::string_view s, CrtkOperatingState& out) noexcept;
    [[nodiscard]] static const char* state_command_to_str(CrtkStateCommand cmd) noexcept;
    [[nodiscard]] static bool str_to_state_command(std::string_view s, CrtkStateCommand& out) noexcept;

private:
    UdpJsonCrtkConfig config_{};
    int sock_fd_{-1};
    uint16_t bound_port_{0};
    sockaddr_in peer_addr_{};
    std::atomic<uint16_t> peer_port_{0};
    std::atomic<uint64_t> tx_packets_{0};
    std::atomic<uint64_t> rx_packets_valid_{0};
    std::atomic<uint64_t> rx_packets_dropped_malformed_{0};
    std::array<char, kMaxDatagramBytes> tx_buf_{};
    std::array<char, kMaxDatagramBytes> rx_buf_{};
};

#ifdef SURGICAL_CORE_HAS_ROS2
struct RclcppCrtkConfig {
    std::string node_name{"surgical_core_dvrk_bridge"};
    std::string arm_namespace{"/PSM1"};
    std::string telemetry_prefix{"/surgical_core/crtk"};
};

/// Optional ROS 2 rclcpp CRTK transport (enabled when rclcpp is found at CMake configure time).
class RclcppCrtkTransport final : public ICrtkTransport {
public:
    explicit RclcppCrtkTransport(RclcppCrtkConfig config = {});
    ~RclcppCrtkTransport() override;

    [[nodiscard]] std::string transport_name() const override;
    bool open() override;
    void close() override;
    [[nodiscard]] bool is_open() const noexcept override { return open_.load(std::memory_order_acquire); }

    bool send_packet(const CrtkPacket& pkt) noexcept override;
    bool recv_packet(CrtkPacket& out_pkt) noexcept override;
    bool send_raw(std::string_view payload) noexcept override;

private:
    struct Impl;
    RclcppCrtkConfig config_{};
    std::unique_ptr<Impl> impl_;
    std::atomic<bool> open_{false};
    HAL::LockFreeRingBuffer<CrtkPacket, 64> rx_ring_{};
};
#endif

struct DvrkCrtkArmConfig {
    std::string arm_namespace{"/PSM1"};
    uint8_t dof{7};
    uint32_t nominal_rate_hz{500};
    uint32_t enable_timeout_ms{200};
    UdpJsonCrtkConfig udp{};
};

/// 6/7-DoF dVRK CRTK robotic arm driver (`IRobotArmDriver` + `as_sensor_driver()`).
class DvrkCrtkArmDriver final : public IRobotArmDriver {
public:
    explicit DvrkCrtkArmDriver(
        DvrkCrtkArmConfig config = {},
        std::shared_ptr<ICrtkTransport> transport = nullptr);
    ~DvrkCrtkArmDriver() override;

    [[nodiscard]] std::string driver_name() const override;
    [[nodiscard]] uint8_t dof() const noexcept override { return config_.dof; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override { return config_.nominal_rate_hz; }

    bool connect() override;
    void disconnect() override;
    bool enable_servo() override;
    bool quick_stop() override;

    [[nodiscard]] bool is_connected() const noexcept override;
    [[nodiscard]] bool is_faulted() const noexcept override { return faulted_; }

    /// Non-blocking, zero-allocation hot-path methods.
    bool poll_state(RobotArmState& out_state) noexcept override;
    bool send_command(const RobotArmCommand& cmd) noexcept override;

    /// CRTK-specific state control & inspection helpers.
    bool send_state_command(CrtkStateCommand cmd) noexcept;
    [[nodiscard]] CrtkOperatingStateInfo crtk_operating_state() const noexcept { return crtk_state_; }
    [[nodiscard]] bool is_homed() const noexcept { return crtk_state_.is_homed; }
    [[nodiscard]] std::shared_ptr<ICrtkTransport> transport() const noexcept { return transport_; }
    [[nodiscard]] uint64_t tx_commands_sent() const noexcept { return tx_seq_; }
    [[nodiscard]] uint64_t safety_freeze_events() const noexcept { return safety_freeze_events_; }
    [[nodiscard]] uint64_t fault_veto_events() const noexcept { return fault_veto_events_; }

private:
    void apply_packet(const CrtkPacket& pkt) noexcept;
    bool transmit_hold_position() noexcept;

    DvrkCrtkArmConfig config_{};
    std::shared_ptr<ICrtkTransport> transport_;
    bool connected_{false};
    bool faulted_{false};
    bool clear_fault_pending_{false};
    uint64_t clear_fault_grace_until_ns_{0};
    bool has_state_packet_{false};
    bool hold_latched_{false};
    bool active_commanding_{false};
    uint64_t tx_seq_{0};
    uint64_t rx_packet_count_{0};
    uint64_t safety_freeze_events_{0};
    uint64_t fault_veto_events_{0};
    RobotArmState state_{};
    CrtkOperatingStateInfo crtk_state_{};
    std::array<float, MAX_ROBOT_ARM_DOF> hold_q_rad_{};
    std::array<float, 16> hold_T_base_ee_{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
};

struct DvrkCrtkSensorConfig {
    std::string arm_namespace{"/PSM1"};
    HAL::SensorModality modality{HAL::SensorModality::OPTICAL_TRACKER_6D};
    uint32_t nominal_rate_hz{500};
    UdpJsonCrtkConfig udp{};
};

/// Standalone read-only CRTK HAL::ISensorDriver subscribing to `measured_cp`/`measured_cf`/`operating_state`.
class DvrkCrtkSensorDriver final : public HAL::ISensorDriver {
public:
    explicit DvrkCrtkSensorDriver(
        DvrkCrtkSensorConfig config = {},
        std::shared_ptr<ICrtkTransport> transport = nullptr);
    ~DvrkCrtkSensorDriver() override;

    [[nodiscard]] std::string driver_name() const override;
    [[nodiscard]] HAL::SensorModality modality() const noexcept override { return config_.modality; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override { return config_.nominal_rate_hz; }
    [[nodiscard]] bool is_volumetric() const noexcept override { return false; }

    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override;

    /// Non-blocking, zero-allocation sensor frame poll. Emits only when `frame_seq` advances.
    bool poll_next_frame(HAL::SensorFrameHeader& out_frame) override;

    [[nodiscard]] std::shared_ptr<ICrtkTransport> transport() const noexcept { return transport_; }
    [[nodiscard]] CrtkOperatingStateInfo crtk_operating_state() const noexcept { return crtk_state_; }

private:
    DvrkCrtkSensorConfig config_{};
    std::shared_ptr<ICrtkTransport> transport_;
    bool running_{false};
    bool faulted_{false};
    bool has_prev_pos_{false};
    uint64_t latest_seq_{0};
    uint64_t last_emitted_seq_{0};
    uint64_t latest_ts_ns_{0};
    std::array<float, 16> latest_T_mm_{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    std::array<float, 3> prev_pos_mm_{0.0f, 0.0f, 0.0f};
    std::array<float, 6> latest_wrench_6d_{};
    CrtkOperatingStateInfo crtk_state_{};
};

struct Ros2CrtkTelemetryConfig {
    std::string topic_prefix{"/surgical_core/crtk"};
    UdpJsonCrtkConfig udp{};
};

/// Compact zero-allocation summary of an image slice for CRTK/ROS 2 telemetry streaming.
struct alignas(64) TelemetryImageSummary {
    uint64_t timestamp_ns{0};
    uint64_t frame_seq{0};
    std::array<char, 32> device_name{"SurgicalCore_Slice"};
    uint32_t width{0};
    uint32_t height{0};
    uint32_t channels{1};
    HAL::SensorModality modality{HAL::SensorModality::OCT_VOLUMETRIC};
    HAL::SensorDType dtype{HAL::SensorDType::FLOAT32};
    std::array<float, 3> pixel_spacing_mm{0.039f, 0.039f, 0.015f};
    std::array<float, 16> T_image_to_world{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    uint32_t payload_bytes{0};
    float mean_intensity{0.0f};
    float max_intensity{0.0f};
    uint32_t checksum_fnv1a{0};
};

/// Non-blocking, zero-allocation HAL::ITelemetrySink with async SPSC publisher thread
/// streaming TRANSFORM, STATUS, and IMAGE metadata/summary over CRTK/ROS2 transport.
class Ros2CrtkTelemetrySink final : public HAL::ITelemetrySink {
public:
    static constexpr size_t kRingCapacity = 128U;

    explicit Ros2CrtkTelemetrySink(
        Ros2CrtkTelemetryConfig config = {},
        std::shared_ptr<ICrtkTransport> transport = nullptr);
    ~Ros2CrtkTelemetrySink() override;

    Ros2CrtkTelemetrySink(const Ros2CrtkTelemetrySink&) = delete;
    Ros2CrtkTelemetrySink& operator=(const Ros2CrtkTelemetrySink&) = delete;

    [[nodiscard]] std::string sink_name() const override;
    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override { return running_.load(std::memory_order_acquire); }

    bool publish_transform(const HAL::TelemetryTransformPacket& pkt) noexcept override;
    bool publish_status(const HAL::TelemetryStatusPacket& pkt) noexcept override;
    bool publish_image_slice(const HAL::TelemetryImageSlicePacket& pkt) noexcept override;

    [[nodiscard]] std::shared_ptr<ICrtkTransport> transport() const noexcept { return transport_; }
    [[nodiscard]] uint64_t published_transforms() const noexcept {
        return published_transforms_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t published_statuses() const noexcept {
        return published_statuses_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t published_image_summaries() const noexcept {
        return published_image_summaries_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t dropped_packets() const noexcept {
        return dropped_packets_.load(std::memory_order_relaxed);
    }

private:
    void publisher_loop();
    bool emit_transform(const HAL::TelemetryTransformPacket& pkt) noexcept;
    bool emit_status(const HAL::TelemetryStatusPacket& pkt) noexcept;
    bool emit_image_summary(const TelemetryImageSummary& img) noexcept;

    Ros2CrtkTelemetryConfig config_{};
    std::shared_ptr<ICrtkTransport> transport_;
    HAL::LockFreeRingBuffer<HAL::TelemetryTransformPacket, kRingCapacity> transform_ring_{};
    HAL::LockFreeRingBuffer<HAL::TelemetryStatusPacket, kRingCapacity> status_ring_{};
    HAL::LockFreeRingBuffer<TelemetryImageSummary, kRingCapacity> image_ring_{};
    std::array<char, UdpJsonCrtkTransport::kMaxDatagramBytes> tx_buf_{};

    std::atomic<bool> running_{false};
    std::thread publisher_thread_;
    std::atomic<uint64_t> published_transforms_{0};
    std::atomic<uint64_t> published_statuses_{0};
    std::atomic<uint64_t> published_image_summaries_{0};
    std::atomic<uint64_t> dropped_packets_{0};
};

struct SimulatedDvrkPeerConfig {
    std::string arm_namespace{"/PSM1"};
    uint8_t dof{7};
    uint32_t publish_rate_hz{500};
    UdpJsonCrtkConfig udp{};
};

/// Deterministic simulated dVRK PSM/MTM CRTK peer over 127.0.0.1 UDP/JSON.
/// Exposed in header for unit tests and Stage 3 E2E multi-modal reuse.
class SimulatedDvrkCrtkPeer {
public:
    explicit SimulatedDvrkCrtkPeer(SimulatedDvrkPeerConfig config = {});
    ~SimulatedDvrkCrtkPeer();

    SimulatedDvrkCrtkPeer(const SimulatedDvrkCrtkPeer&) = delete;
    SimulatedDvrkCrtkPeer& operator=(const SimulatedDvrkCrtkPeer&) = delete;

    bool start();
    void stop();
    [[nodiscard]] bool is_running() const noexcept { return running_.load(std::memory_order_acquire); }

    [[nodiscard]] uint16_t bound_port() const noexcept { return transport_->bound_port(); }
    void set_peer_port(uint16_t port) noexcept { transport_->set_peer_port(port); }

    void inject_fault(bool fault_active) noexcept;
    void inject_heartbeat_dropout(bool drop_all_tx) noexcept;
    void inject_external_wrench(const std::array<float, 6>& wrench_6d) noexcept;

    [[nodiscard]] RobotArmState current_state() const;
    [[nodiscard]] CrtkOperatingStateInfo current_crtk_state() const;
    [[nodiscard]] uint64_t received_command_count() const noexcept {
        return rx_commands_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t published_cycle_count() const noexcept {
        return tx_cycles_.load(std::memory_order_relaxed);
    }

private:
    void peer_loop();
    void handle_command_packet(const CrtkPacket& pkt);
    void step_kinematics();
    void publish_state_cycle();

    SimulatedDvrkPeerConfig config_{};
    std::shared_ptr<UdpJsonCrtkTransport> transport_;
    SerialRobotModel robot_model_;

    mutable std::mutex state_mutex_;
    RobotArmState state_{};
    CrtkOperatingStateInfo crtk_state_{};
    std::array<float, MAX_ROBOT_ARM_DOF> target_q_rad_{};
    std::array<float, MAX_ROBOT_ARM_DOF> target_tau_nm_{};
    std::array<float, 16> target_T_mm_{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    bool has_target_q_{false};
    bool has_target_T_{false};
    std::array<float, 6> injected_wrench_{};

    std::atomic<bool> running_{false};
    std::atomic<bool> fault_injected_{false};
    std::atomic<bool> dropout_injected_{false};
    std::atomic<uint64_t> rx_commands_{0};
    std::atomic<uint64_t> tx_cycles_{0};
    std::thread peer_thread_;
};

/// JSON config factories.
[[nodiscard]] std::shared_ptr<DvrkCrtkArmDriver> create_dvrk_crtk_arm_from_json(
    const std::string& json_config);

[[nodiscard]] std::shared_ptr<DvrkCrtkSensorDriver> create_dvrk_crtk_sensor_from_json(
    const std::string& json_config);

[[nodiscard]] std::shared_ptr<Ros2CrtkTelemetrySink> create_ros2_crtk_sink_from_json(
    const std::string& json_config);

} // namespace SurgicalCore::Robotics
