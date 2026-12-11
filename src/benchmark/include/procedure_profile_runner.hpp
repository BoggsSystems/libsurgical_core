#pragma once

#include "actuator_driver_interface.hpp"
#include "blackbox_524b_recorder.hpp"
#include "fpga_bus_interface.hpp"
#include "hal_driver_registry.hpp"
#include "multimodal_actuator_drivers.hpp"
#include "multimodal_sensor_twins.hpp"
#include "onnx_container_guard.hpp"
#include "sensor_driver_interface.hpp"
#include "sensor_multiplexer_ring.hpp"
#include "surgical_core/robotics/robot_arm_driver_interface.hpp"
#include "telemetry_sink_interface.hpp"
#include "virtual_fpga_bus.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace SurgicalCore::Benchmark {

struct ProfileSensorSlotConfig {
    uint8_t              slot_id{0};
    std::string          driver_id;
    uint32_t             rate_hz{30};
    std::array<uint32_t, 4> dims{0, 0, 0, 0};
    std::array<float, 3> voxel_um{39.0f, 39.0f, 15.0f};
    float                min_confidence{0.80f};
    float                max_force_n{0.0f};
    std::string          driver_config_json{"{}"};
};

struct ProfileAiContainerConfig {
    std::string onnx_uri;
    std::string onnx_sha256;
    bool        is_synthetic_benchmark_only{true};
    std::string customer_liability_signoff_id;
};

struct ProfileActuatorPhyConfig {
    uint8_t     phy_id{0};
    std::string driver_id;
    uint32_t    pacer_hz{20000};
    uint16_t    max_ch_c_counts{32000};
    std::string driver_config_json{"{}"};
};

struct ProfileFpgaSafetyConfig {
    uint32_t max_motion_um{80};
    uint32_t min_sdf_floor_um{75};
    uint32_t watchdog_timeout_ms{10};
    bool     require_foot_pedal{true};
    bool     require_ecg_rwave_sync{false};
};

struct WorkstationProfileConfig {
    std::string                           profile_id;
    std::string                           indication_id;
    std::string                           display_name;
    std::string                           badge;
    std::string                           schema_version{"2.0.0"};
    std::string                           specialty;
    std::vector<ProfileSensorSlotConfig>  sensor_slots;
    ProfileAiContainerConfig              ai_container;
    std::vector<ProfileActuatorPhyConfig> actuator_phys;
    ProfileFpgaSafetyConfig               fpga_bar0_safety;
    std::vector<std::string>              preflight_checks;
    bool                                  loaded_from_disk{false};
    std::string                           source_path;
};

struct ArmingValidationReport {
    bool        virtual_hil_armed{false};
    std::string virtual_hil_reason;
    bool        physical_silicon_vetoed{false};
    std::string physical_silicon_reason;
    std::string resolved_onnx_path;
    std::string computed_sha256_hex;
    std::string technician_pubkey_pem;
    std::string technician_ecdsa_sig_hex;
};

struct SteadyStateBenchmarkMetrics {
    bool     passed{false};
    uint32_t frames_executed{0};
    uint32_t active_sensor_slots{0};
    uint8_t  primary_phy_id{0};
    uint32_t pacer_hz{0};
    bool     real_onnx_weights_executed{false};
    double   mean_loop_latency_ms{0.0};
    double   p99_loop_latency_ms{0.0};
    double   min_loop_latency_ms{0.0};
    double   max_loop_latency_ms{0.0};
    double   mean_onnx_inference_ms{0.0};
    /// Mean wall time spent lock-stepping with the FPGA pacer per frame (simulated RTL clock cycles on
    /// VerilatorFPGABus; ~0 on VirtualFPGABus). Excluded from the host loop latency figures above.
    double   mean_hw_pacer_sync_ms{0.0};
    int32_t  steady_state_min_sdf_um{0};
    uint32_t phy_frames_dispatched{0};
    uint64_t blackbox_frames_recorded{0};
};

struct ClosedLoopKinematicsTelemetry {
    std::array<float, 3>     target_centroid_sensor_mm{0.0f, 0.0f, 0.0f};
    std::array<float, 3>     min_sdf_vector_sensor_um{0.0f, 0.0f, 0.0f};
    std::array<float, 3>     target_world_mm{0.0f, 0.0f, 0.0f};
    std::array<float, 3>     target_actuator_mm{0.0f, 0.0f, 0.0f};
    std::array<float, 3>     clamped_actuator_mm{0.0f, 0.0f, 0.0f};
    float                    registration_residual_um{0.0f};
    float                    max_registration_error_um{75.0f};
    bool                     registration_veto_triggered{false};
    bool                     workspace_clamped{false};
    HAL::ActuatorSetpoint    last_setpoint{};
    HAL::PackedActuatorFrame last_packed_frame{};
};

enum class HazardScenario : uint8_t {
    SUPRATHRESHOLD_MOTION_OR_FORCE  = 0,
    ANATOMICAL_SDF_FLOOR_BREACH     = 1,
    SENSOR_CONFIDENCE_DROPOUT       = 2,
    BAR0_FRAME_PARITY_CORRUPTION    = 3,
    MODALITY_SPECIFIC_HARDWARE_GATE = 4
};

struct HazardVerificationResult {
    bool                passed{false};
    std::string         profile_id;
    HazardScenario      scenario{HazardScenario::SUPRATHRESHOLD_MOTION_OR_FORCE};
    std::string         scenario_name;
    std::string         iso14971_hazard_id;
    HAL::InterlockCause expected_cause{HAL::InterlockCause::NONE};
    HAL::InterlockCause latched_cause{HAL::InterlockCause::NONE};
    uint32_t            fault_clk_delta{0};
    uint32_t            post_trip_pulses{0};
    std::string         ledger_entry_sha256;
    std::string         ledger_ecdsa_sig_hex;
    bool                ledger_integrity_verified{false};
    bool                ecdsa_sig_verified{false};
    bool                vv_certificate_verified{false};
};

/**
 * @brief FPGA BAR0 backend selection for ProcedureProfileRunner.
 *
 * `Auto` resolves to the cycle-accurate `VerilatorFPGABus` (Verilator-compiled
 * `sc_artix7_pcie_top.sv` + `sc_pcie_axi_bridge.sv` + `sc_fpga_top.sv`) whenever the build defines
 * `SURGICAL_CORE_HAS_VERILATOR`, otherwise to the behavioral `VirtualFPGABus`. The environment
 * variable `SURGICAL_CORE_FPGA_BACKEND=virtual|verilator` overrides `Auto`.
 */
enum class FpgaBackendPreference : uint8_t {
    Auto      = 0,
    Virtual   = 1,
    Verilator = 2
};

/**
 * @brief End-to-End Multi-Modal Procedure Profile Runner & 20-Scenario Hazard Matrix Verifier.
 *
 * Consumes a `WorkstationProfilePacket v2.0` JSON profile (from disk or standalone embedded fallback),
 * validates cryptographic ONNX Bright-Line arming (`OnnxContainerGuard`), wires multi-slot sensor
 * twins into `SensorMultiplexerRing`, executes real 3D ONNX inference (`micro_unet3d_64.onnx`) +
 * 3D `d_SDF` margin clearance, drives 64-bit even-parity `PackedActuatorFrame` words into `BAR0`,
 * records 64-byte Zero-PHI `BlackBox524BFrame` telemetry, and verifies 5 deterministic ISO 14971
 * hardware hazard cutoffs per modality (`<= 2` FPGA clocks, `0` post-trip pulses, ECDSA signed ledger).
 */
class ProcedureProfileRunner {
public:
    ProcedureProfileRunner();
    /// Injects a specific IFPGABus backend (VirtualFPGABus, VerilatorFPGABus, LinuxFPGABus, ...).
    explicit ProcedureProfileRunner(std::shared_ptr<HAL::IFPGABus> fpga_bus);
    /// Selects the backend by preference (see FpgaBackendPreference).
    explicit ProcedureProfileRunner(FpgaBackendPreference backend);
    ~ProcedureProfileRunner();

    ProcedureProfileRunner(const ProcedureProfileRunner&) = delete;
    ProcedureProfileRunner& operator=(const ProcedureProfileRunner&) = delete;

    /// Creates the FPGA BAR0 backend for a preference (Auto honours SURGICAL_CORE_FPGA_BACKEND).
    [[nodiscard]] static std::shared_ptr<HAL::IFPGABus> make_fpga_bus(
        FpgaBackendPreference backend = FpgaBackendPreference::Auto);
    /// True when this build links the Verilator RTL models (SURGICAL_CORE_HAS_VERILATOR).
    [[nodiscard]] static constexpr bool verilator_rtl_available() noexcept {
#ifdef SURGICAL_CORE_HAS_VERILATOR
        return true;
#else
        return false;
#endif
    }

    /// Replaces the FPGA BAR0 backend (takes effect on the next configure_and_arm()).
    void set_fpga_bus(std::shared_ptr<HAL::IFPGABus> fpga_bus);
    /// Active FPGA BAR0 backend (created lazily on first configure_and_arm() if not injected).
    [[nodiscard]] std::shared_ptr<HAL::IFPGABus> fpga_bus() const noexcept;
    [[nodiscard]] std::string fpga_backend_name() const;

    [[nodiscard]] static std::vector<std::string> canonical_profile_ids();
    [[nodiscard]] static std::string embedded_canonical_profile_json(const std::string& profile_id);
    [[nodiscard]] static const char* hazard_scenario_label(HazardScenario scenario) noexcept;
    [[nodiscard]] static const char* interlock_cause_label(HAL::InterlockCause cause) noexcept;

    bool load_profile_json(const std::string& json_str, std::string& out_error);
    bool load_profile_file(const std::string& file_path, std::string& out_error);
    bool load_canonical_profile(const std::string& profile_id, std::string& out_error);

    bool configure_and_arm(std::string& out_error);

    /// Replaces a registered sensor slot driver (e.g., to drive live SE(3) T_sensor_to_world[16] frames).
    bool replace_sensor_slot_driver(uint8_t slot_id, std::shared_ptr<HAL::ISensorDriver> driver);

    /// Attaches a 6/7-DoF robotic arm driver (e.g., KUKA FRI, Franka FCI, dVRK CRTK).
    bool attach_robot_arm_driver(std::shared_ptr<Robotics::IRobotArmDriver> arm_driver);
    [[nodiscard]] std::shared_ptr<Robotics::IRobotArmDriver> robot_arm_driver() const noexcept;

    /// Attaches a non-blocking telemetry sink (e.g., OpenIGTLinkServerSink, Ros2CrtkTelemetrySink).
    bool add_telemetry_sink(std::shared_ptr<HAL::ITelemetrySink> sink);
    void clear_telemetry_sinks();

    /// Configures calibrated SE(3) T_world_to_actuator (row-major 4x4, translation in mm at [3],[7],[11]).
    void set_world_to_actuator_transform(const std::array<float, 16>& T_world_to_actuator_row_major) noexcept;
    [[nodiscard]] std::array<float, 16> get_world_to_actuator_transform() const noexcept;

    /// Configures maximum allowed 3D registration residual before SAF-01 registration veto trips.
    void set_max_registration_error_um(float max_error_um) noexcept;
    void inject_registration_residual_um(float residual_um) noexcept;

    /// Overrides the active profile's SAF-01 d_SDF safety floor threshold in micrometers.
    void set_safety_floor_um(uint32_t safety_floor_um) noexcept;

    /// Supplies Root-CA-certified technician manifest credentials verified by ApplianceMtlsDaemon.
    void set_verified_signer_credentials(
        std::string technician_cert_pem,
        std::string technician_pubkey_pem,
        std::string technician_ecdsa_sig_hex) {
        verified_tech_cert_pem_   = std::move(technician_cert_pem);
        verified_tech_pubkey_pem_ = std::move(technician_pubkey_pem);
        verified_tech_sig_hex_    = std::move(technician_ecdsa_sig_hex);
    }

    /// Executes a single deterministic closed-loop tick (Sensor Ring -> 3D ONNX -> SE(3) Registration -> Trajectory/PHY -> 524B).
    bool step_closed_loop_tick(
        double* out_loop_ms = nullptr,
        double* out_onnx_ms = nullptr,
        int32_t* out_min_sdf_um = nullptr);

    [[nodiscard]] ClosedLoopKinematicsTelemetry last_kinematics_telemetry() const noexcept;

    [[nodiscard]] SteadyStateBenchmarkMetrics run_steady_state_benchmark(uint32_t frame_count = 25);
    [[nodiscard]] HazardVerificationResult run_hazard_scenario(HazardScenario scenario);

    [[nodiscard]] const WorkstationProfileConfig& profile() const noexcept { return profile_; }
    [[nodiscard]] const ArmingValidationReport& arming_report() const noexcept { return arming_report_; }
    [[nodiscard]] const Safety::BlackBox524BRecorder& blackbox_recorder() const noexcept;
    [[nodiscard]] std::string export_vv_certificate_json() const;

private:
    WorkstationProfileConfig profile_{};
    ArmingValidationReport   arming_report_{};
    bool                     profile_loaded_{false};
    bool                     is_armed_{false};
    std::string              verified_tech_cert_pem_;
    std::string              verified_tech_pubkey_pem_;
    std::string              verified_tech_sig_hex_;

    struct Impl;
    std::unique_ptr<Impl> impl_;

    bool rearm_bar0_nominal();
    void restore_physical_safety_loop();
    [[nodiscard]] uint64_t pacer_frame_period_ns() const noexcept;
    bool execute_single_closed_loop_tick(double& out_loop_ms, double& out_onnx_ms, int32_t& out_min_sdf_um);
    [[nodiscard]] HAL::ActuatorSetpoint build_nominal_setpoint(uint32_t tick_idx, bool gate_open) const noexcept;
    [[nodiscard]] HAL::ActuatorSetpoint compute_se3_closed_loop_setpoint(
        const std::array<float, 3>& target_actuator_mm,
        bool gate_open,
        bool has_positive_margin,
        bool ecg_window_ok,
        std::array<float, 3>& out_clamped_mm,
        bool& out_was_clamped) noexcept;
};

} // namespace SurgicalCore::Benchmark
