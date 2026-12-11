#include "procedure_profile_runner.hpp"

#include "f_theta_compensator.hpp"
#include "galvo_trajectory_planner.hpp"
#include "hand_eye_calibrator.hpp"
#include "margin_clearance_calculator.hpp"
#include "model_config.hpp"
#include "onnx_inference_engine.hpp"
#include "tensorrt_inference_engine.hpp"
#include "segmentation_types.hpp"
#include "spatial_registration_engine.hpp"
#include "svo_volume.hpp"
#include "surgical_core/robotics/lab_robot_arm_adapters.hpp"

#ifdef SURGICAL_CORE_HAS_VERILATOR
#include "verilator_fpga_bus.hpp"
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <numeric>
#include <sstream>
#include <thread>

namespace SurgicalCore::Benchmark {

namespace {

// ---------------------------------------------------------------------------
// Standalone Zero-Dependency Recursive-Descent JSON Parser (v2.0 Profile Schema)
// ---------------------------------------------------------------------------
struct JsonNode {
    enum class Kind : uint8_t { Null, Bool, Number, String, Array, Object };
    Kind                            kind{Kind::Null};
    bool                            bool_val{false};
    double                          num_val{0.0};
    std::string                     str_val;
    std::vector<JsonNode>           arr_val;
    std::map<std::string, JsonNode> obj_val;

    [[nodiscard]] bool is_object() const noexcept { return kind == Kind::Object; }
    [[nodiscard]] bool is_array() const noexcept { return kind == Kind::Array; }
    [[nodiscard]] bool is_string() const noexcept { return kind == Kind::String; }
    [[nodiscard]] bool is_number() const noexcept { return kind == Kind::Number; }
    [[nodiscard]] bool is_bool() const noexcept { return kind == Kind::Bool; }

    [[nodiscard]] const JsonNode* find(const std::string& key) const noexcept {
        if (kind != Kind::Object) return nullptr;
        const auto it = obj_val.find(key);
        return (it == obj_val.end()) ? nullptr : &it->second;
    }

    [[nodiscard]] std::string get_str(const std::string& key, const std::string& def = {}) const {
        const auto* n = find(key);
        return (n && n->is_string()) ? n->str_val : def;
    }

    [[nodiscard]] double get_num(const std::string& key, double def = 0.0) const noexcept {
        const auto* n = find(key);
        return (n && n->is_number()) ? n->num_val : def;
    }

    [[nodiscard]] bool get_bool(const std::string& key, bool def = false) const noexcept {
        const auto* n = find(key);
        return (n && n->is_bool()) ? n->bool_val : def;
    }
};

class ProfileJsonParser {
public:
    explicit ProfileJsonParser(const std::string& src) : src_(src) {}

    bool parse(JsonNode& out, std::string& err) {
        skip_ws();
        if (!parse_value(out, err)) return false;
        skip_ws();
        if (pos_ != src_.size()) {
            err = "Unexpected trailing characters after JSON root";
            return false;
        }
        return true;
    }

private:
    const std::string& src_;
    size_t             pos_{0};

    void skip_ws() noexcept {
        while (pos_ < src_.size() &&
               (src_[pos_] == ' ' || src_[pos_] == '\t' || src_[pos_] == '\r' || src_[pos_] == '\n')) {
            ++pos_;
        }
    }

    bool parse_value(JsonNode& out, std::string& err) {
        skip_ws();
        if (pos_ >= src_.size()) {
            err = "Unexpected end of JSON input";
            return false;
        }
        const char c = src_[pos_];
        if (c == '{') return parse_object(out, err);
        if (c == '[') return parse_array(out, err);
        if (c == '"') {
            out = JsonNode{};
            out.kind = JsonNode::Kind::String;
            return parse_string(out.str_val, err);
        }
        if (c == 't' && src_.compare(pos_, 4, "true") == 0) {
            pos_ += 4;
            out = JsonNode{};
            out.kind = JsonNode::Kind::Bool;
            out.bool_val = true;
            return true;
        }
        if (c == 'f' && src_.compare(pos_, 5, "false") == 0) {
            pos_ += 5;
            out = JsonNode{};
            out.kind = JsonNode::Kind::Bool;
            out.bool_val = false;
            return true;
        }
        if (c == 'n' && src_.compare(pos_, 4, "null") == 0) {
            pos_ += 4;
            out = JsonNode{};
            out.kind = JsonNode::Kind::Null;
            return true;
        }
        if (c == '-' || (c >= '0' && c <= '9')) {
            return parse_number(out, err);
        }
        err = std::string("Unexpected JSON token '") + c + "'";
        return false;
    }

    bool parse_string(std::string& out, std::string& err) {
        if (pos_ >= src_.size() || src_[pos_] != '"') {
            err = "Expected '\"'";
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < src_.size()) {
            const char c = src_[pos_++];
            if (c == '"') return true;
            if (c == '\\') {
                if (pos_ >= src_.size()) {
                    err = "Unterminated string escape";
                    return false;
                }
                const char esc = src_[pos_++];
                switch (esc) {
                    case '"':  out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/':  out.push_back('/'); break;
                    case 'b':  out.push_back('\b'); break;
                    case 'f':  out.push_back('\f'); break;
                    case 'n':  out.push_back('\n'); break;
                    case 'r':  out.push_back('\r'); break;
                    case 't':  out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4 > src_.size()) {
                            err = "Incomplete \\uXXXX escape";
                            return false;
                        }
                        unsigned long cp = 0;
                        try {
                            cp = std::stoul(src_.substr(pos_, 4), nullptr, 16);
                        } catch (...) {
                            err = "Invalid hex in \\uXXXX escape";
                            return false;
                        }
                        pos_ += 4;
                        if (cp <= 0x7FU) {
                            out.push_back(static_cast<char>(cp));
                        } else if (cp <= 0x7FFU) {
                            out.push_back(static_cast<char>(0xC0U | ((cp >> 6) & 0x1FU)));
                            out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
                        } else {
                            out.push_back(static_cast<char>(0xE0U | ((cp >> 12) & 0x0FU)));
                            out.push_back(static_cast<char>(0x80U | ((cp >> 6) & 0x3FU)));
                            out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
                        }
                        break;
                    }
                    default:
                        out.push_back(esc);
                        break;
                }
            } else {
                out.push_back(c);
            }
        }
        err = "Unterminated JSON string";
        return false;
    }

    bool parse_number(JsonNode& out, std::string& err) {
        const size_t start = pos_;
        if (src_[pos_] == '-') ++pos_;
        while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        if (pos_ < src_.size() && src_[pos_] == '.') {
            ++pos_;
            while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
            while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        }
        try {
            out = JsonNode{};
            out.kind = JsonNode::Kind::Number;
            out.num_val = std::stod(src_.substr(start, pos_ - start));
            return true;
        } catch (...) {
            err = "Invalid JSON numeric literal";
            return false;
        }
    }

    bool parse_array(JsonNode& out, std::string& err) {
        ++pos_; // '['
        out = JsonNode{};
        out.kind = JsonNode::Kind::Array;
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (pos_ < src_.size()) {
            JsonNode elem{};
            if (!parse_value(elem, err)) return false;
            out.arr_val.push_back(std::move(elem));
            skip_ws();
            if (pos_ < src_.size() && src_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < src_.size() && src_[pos_] == ']') {
                ++pos_;
                return true;
            }
            err = "Expected ',' or ']' in JSON array";
            return false;
        }
        err = "Unterminated JSON array";
        return false;
    }

    bool parse_object(JsonNode& out, std::string& err) {
        ++pos_; // '{'
        out = JsonNode{};
        out.kind = JsonNode::Kind::Object;
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (pos_ < src_.size()) {
            skip_ws();
            std::string key;
            if (!parse_string(key, err)) return false;
            skip_ws();
            if (pos_ >= src_.size() || src_[pos_] != ':') {
                err = "Expected ':' after JSON object key";
                return false;
            }
            ++pos_;
            JsonNode val{};
            if (!parse_value(val, err)) return false;
            out.obj_val[std::move(key)] = std::move(val);
            skip_ws();
            if (pos_ < src_.size() && src_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < src_.size() && src_[pos_] == '}') {
                ++pos_;
                return true;
            }
            err = "Expected ',' or '}' in JSON object";
            return false;
        }
        err = "Unterminated JSON object";
        return false;
    }
};

// Fast high-rate Stereo RGB-D CV surface pose/confidence sensor twin
class StereoRgbdCvTrackerTwin final : public HAL::VirtualSensorTwinBase {
public:
    explicit StereoRgbdCvTrackerTwin(uint32_t rate_hz = 120)
        : VirtualSensorTwinBase("Stereo_RGBD_CV_Pose_Twin",
                                HAL::SensorModality::STEREO_RGBD_CV,
                                rate_hz,
                                false)
    {
    }

protected:
    void synthesize_base_volume(std::vector<float>& volume) override {
        volume.clear();
    }
};

uint64_t monotonic_now_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

std::string extract_json_hex_field(const std::string& json, const std::string& key) {
    const std::string pat = "\"" + key + "\": \"";
    const size_t pos = json.find(pat);
    if (pos == std::string::npos) return {};
    const size_t start = pos + pat.size();
    const size_t end = json.find('"', start);
    if (end == std::string::npos) return {};
    return json.substr(start, end - start);
}

std::shared_ptr<HAL::IVirtualSensorTwin> create_sensor_twin_for_slot(const ProfileSensorSlotConfig& slot) {
    if (slot.driver_id == "oct_volumetric") {
        return std::make_shared<HAL::OctVolumetricSensorTwin>();
    }
    if (slot.driver_id == "ultrasound_3d_pa") {
        return std::make_shared<HAL::Ultrasound3DSensorTwin>();
    }
    if (slot.driver_id == "fluorescence_hyper") {
        return std::make_shared<HAL::FluorescenceRgbdSensorTwin>();
    }
    if (slot.driver_id == "intraluminal_ivus") {
        return std::make_shared<HAL::IntraluminalIvusSensorTwin>();
    }
    if (slot.driver_id == "optical_tracker_6d") {
        return std::make_shared<HAL::OpticalTracker6DSensorTwin>();
    }
    if (slot.driver_id == "force_bio_telemetry") {
        return std::make_shared<HAL::ForceEcgTelemetryTwin>();
    }
    if (slot.driver_id == "stereo_rgbd_cv") {
        return std::make_shared<StereoRgbdCvTrackerTwin>(slot.rate_hz);
    }
    return nullptr;
}

std::unique_ptr<HAL::MultimodalActuatorDriverBase> create_actuator_driver_for_phy(
    const ProfileActuatorPhyConfig& phy)
{
    if (phy.driver_id == "xy2_100_galvo" || phy.phy_id == 0U) {
        return std::make_unique<HAL::Xy2GalvoActuatorDriver>();
    }
    if (phy.driver_id == "hifu_phased_array_spi" || phy.phy_id == 1U) {
        return std::make_unique<HAL::HifuSpiActuatorDriver>();
    }
    if (phy.driver_id == "robot_wrist_canfd" || phy.phy_id == 2U) {
        return std::make_unique<HAL::RobotCanFdActuatorDriver>();
    }
    if (phy.driver_id == "piezo_stage_dac" || phy.phy_id == 3U) {
        return std::make_unique<HAL::PiezoDacActuatorDriver>();
    }
    if (phy.driver_id == "ire_hv_opto_gate" || phy.phy_id == 4U) {
        return std::make_unique<HAL::IreHvActuatorDriver>();
    }
    return nullptr;
}

std::string resolve_onnx_disk_path(const std::string& onnx_uri) {
    std::vector<std::string> candidates = {
        onnx_uri,
        "../" + onnx_uri,
        "../../" + onnx_uri
    };
#ifdef SURGICAL_CORE_ROOT_DIR_STR
    candidates.push_back(std::string(SURGICAL_CORE_ROOT_DIR_STR) + "/" + onnx_uri);
#endif
    for (const auto& cand : candidates) {
        std::error_code ec;
        if (std::filesystem::exists(cand, ec) && std::filesystem::is_regular_file(cand, ec)) {
            return std::filesystem::canonical(cand, ec).string();
        }
    }
    return onnx_uri;
}

std::string serialize_json_node(const JsonNode& node) {
    switch (node.kind) {
        case JsonNode::Kind::Null: return "null";
        case JsonNode::Kind::Bool: return node.bool_val ? "true" : "false";
        case JsonNode::Kind::Number: {
            char buf[64]{};
            std::snprintf(buf, sizeof(buf), "%.9g", node.num_val);
            return std::string(buf);
        }
        case JsonNode::Kind::String: {
            std::string out = "\"";
            for (char c : node.str_val) {
                if (c == '"' || c == '\\') out.push_back('\\');
                out.push_back(c);
            }
            out.push_back('"');
            return out;
        }
        case JsonNode::Kind::Array: {
            std::string out = "[";
            for (size_t i = 0; i < node.arr_val.size(); ++i) {
                if (i > 0U) out.push_back(',');
                out += serialize_json_node(node.arr_val[i]);
            }
            out.push_back(']');
            return out;
        }
        case JsonNode::Kind::Object: {
            std::string out = "{";
            bool first = true;
            for (const auto& [k, v] : node.obj_val) {
                if (!first) out.push_back(',');
                first = false;
                out += "\"" + k + "\":" + serialize_json_node(v);
            }
            out.push_back('}');
            return out;
        }
    }
    return "{}";
}

} // namespace

// ---------------------------------------------------------------------------
// PIMPL Implementation Holding Live HAL, ONNX Engine & 524B Recorder
// ---------------------------------------------------------------------------
struct ProcedureProfileRunner::Impl {
    HAL::SensorMultiplexerRing                               sensor_ring{};
    std::vector<std::shared_ptr<HAL::IVirtualSensorTwin>>    sensor_twins{};
    std::unique_ptr<HAL::MultimodalActuatorDriverBase>       actuator_driver{};
    std::shared_ptr<HAL::IFPGABus>                           fpga_bus{};
    bool                                                     fpga_bus_injected{false};
    FpgaBackendPreference                                    fpga_backend_pref{FpgaBackendPreference::Auto};
    Safety::BlackBox524BRecorder                             blackbox{};

    std::unique_ptr<AI::ONNXInferenceEngine>                 onnx_engine{};
    std::unique_ptr<AI::TensorRTInferenceEngine>             trt_engine{};
    std::unique_ptr<Reconstruction::SVOVolume>               svo_volume{};

    [[nodiscard]] AI::ISegmentationEngine* active_seg_engine() const noexcept {
        if (trt_engine && trt_engine->is_hardware_accelerated()) {
            return trt_engine.get();
        }
        return onnx_engine.get();
    }
    AI::VoxelProbabilityMap                                  prob_map{};
    AI::MarginMesh                                           tumor_mesh{};
    std::unique_ptr<AI::MarginClearanceCalculator>           clearance_calc{};
    AI::MarginClearanceReport                                clearance_report{};

    // Closed-Loop 3D SE(3) Registration, Hand-Eye Calibration & F-Theta Trajectory Planning
    Registration::SpatialRegistrationEngine                  registration_engine{};
    std::shared_ptr<Ablation::FThetaCompensator>             f_theta_compensator{};
    std::unique_ptr<Ablation::GalvoTrajectoryPlanner>        trajectory_planner{};
    std::vector<Ablation::Point3D>                           trajectory_waypoints_mm{};
    std::vector<Ablation::GalvoTrajectoryPoint>              planned_trajectory{};
    Ablation::Point3D                                        prev_commanded_actuator_mm{0.0f, 0.0f, 0.0f};
    bool                                                     has_prev_actuator_target{false};

    bool                                                     has_custom_world_to_actuator{false};
    Registration::Matrix4x4f                                 custom_world_to_actuator{Registration::Matrix4x4f::identity()};
    bool                                                     has_custom_max_reg_error{false};
    float                                                    max_registration_error_um{80.0f};
    float                                                    injected_registration_residual_um{0.0f};
    ClosedLoopKinematicsTelemetry                            last_kinematics{};

    float    required_min_confidence{0.80f};
    float    max_allowed_force_n{0.0f};
    uint32_t pacer_cycles{5000U};
    double   last_pacer_sync_ms{0.0};
    uint64_t rtl_clk_tick{0ULL};
    uint32_t loop_seq{0U};

    // External 6/7-DoF Robot Arm & Real-Time Telemetry Out Sinks
    std::shared_ptr<Robotics::IRobotArmDriver>     robot_arm_driver{};
    bool                                           robot_arm_attached{false};
    std::vector<std::shared_ptr<HAL::ITelemetrySink>> telemetry_sinks{};
    Robotics::RobotArmCommand                      arm_cmd_scratch{};
    Robotics::RobotArmState                        arm_state_scratch{};
    HAL::TelemetryTransformPacket                  telem_transform_scratch{};
    HAL::TelemetryStatusPacket                     telem_status_scratch{};
    HAL::TelemetryImageSlicePacket                 telem_image_scratch{};
};

ProcedureProfileRunner::ProcedureProfileRunner()
    : impl_(std::make_unique<Impl>())
{
    Robotics::register_builtin_robotics_drivers(HAL::HalDriverRegistry::instance());
}

ProcedureProfileRunner::ProcedureProfileRunner(std::shared_ptr<HAL::IFPGABus> fpga_bus)
    : impl_(std::make_unique<Impl>())
{
    Robotics::register_builtin_robotics_drivers(HAL::HalDriverRegistry::instance());
    set_fpga_bus(std::move(fpga_bus));
}

ProcedureProfileRunner::ProcedureProfileRunner(FpgaBackendPreference backend)
    : impl_(std::make_unique<Impl>())
{
    Robotics::register_builtin_robotics_drivers(HAL::HalDriverRegistry::instance());
    impl_->fpga_backend_pref = backend;
}

std::shared_ptr<HAL::IFPGABus> ProcedureProfileRunner::make_fpga_bus(FpgaBackendPreference backend) {
    if (backend == FpgaBackendPreference::Auto) {
        const char* env = std::getenv("SURGICAL_CORE_FPGA_BACKEND");
        const std::string sel = (env != nullptr) ? std::string(env) : std::string();
        if (sel == "virtual" || sel == "VIRTUAL") {
            backend = FpgaBackendPreference::Virtual;
        } else if (sel == "verilator" || sel == "VERILATOR") {
            backend = FpgaBackendPreference::Verilator;
        } else {
            backend = verilator_rtl_available() ? FpgaBackendPreference::Verilator : FpgaBackendPreference::Virtual;
        }
    }
#ifdef SURGICAL_CORE_HAS_VERILATOR
    if (backend == FpgaBackendPreference::Verilator) {
        // Cycle-accurate Artix-7 top: sc_artix7_pcie_top -> sc_pcie_axi_bridge -> sc_fpga_top (PCIe Gen2 TLPs)
        return std::make_shared<HAL::VerilatorFPGABus>();
    }
#endif
    // Use 250 ms scheduler-safe background watchdog window during synchronous host AI loops;
    // exact hardware watchdog_timeout_ms (5-10 ms) is applied when testing WATCHDOG_TIMEOUT.
    return std::make_shared<HAL::VirtualFPGABus>(250U);
}

void ProcedureProfileRunner::set_fpga_bus(std::shared_ptr<HAL::IFPGABus> fpga_bus) {
    impl_->fpga_bus = std::move(fpga_bus);
    impl_->fpga_bus_injected = (impl_->fpga_bus != nullptr);
    is_armed_ = false;
}

std::shared_ptr<HAL::IFPGABus> ProcedureProfileRunner::fpga_bus() const noexcept {
    return impl_->fpga_bus;
}

std::string ProcedureProfileRunner::fpga_backend_name() const {
    return impl_->fpga_bus ? std::string(impl_->fpga_bus->backend_name()) : std::string("<unbound>");
}

uint64_t ProcedureProfileRunner::pacer_frame_period_ns() const noexcept {
    return static_cast<uint64_t>(impl_->pacer_cycles) * 10ULL;   // 100 MHz sys_clk
}

void ProcedureProfileRunner::restore_physical_safety_loop() {
    auto& fpga = *impl_->fpga_bus;
    // Physical Zone-A loop nominal: 24V E-Stop closed, optical fiber intact, dead-man pedal held,
    // shutter blade free, cardiac R-wave window open.
    fpga.set_estop_loop_closed(true);
    fpga.set_fiber_intact(true);
    fpga.set_foot_pedal_pressed(true);
    fpga.set_galvo_following_error(false);
    fpga.set_simulated_shutter_stuck(false);
    fpga.set_ecg_rwave_window_ok(true);
}

ProcedureProfileRunner::~ProcedureProfileRunner() {
    if (impl_) {
        impl_->sensor_ring.stop_all();
    }
}

std::vector<std::string> ProcedureProfileRunner::canonical_profile_ids() {
    return {
        "oct_laser_microablation",
        "ultrasound_hifu_ablation",
        "fluorescence_robot_resection",
        "ivus_ecg_pulsed_field"
    };
}

std::string ProcedureProfileRunner::embedded_canonical_profile_json(const std::string& profile_id) {
    if (profile_id == "oct_laser_microablation") {
        return R"JSON({
  "profile_id": "oct_laser_microablation",
  "indication_id": "oct_laser_microablation",
  "display_name": "3D OCT + Stereo -> 20 kHz Cold Laser Micro-Ablation",
  "badge": "OCT-LSR",
  "schema_version": "2.0.0",
  "specialty": "Cutaneous & Microsurgical Oncology",
  "sensor_slots": [
    {
      "slot_id": 0,
      "driver_id": "oct_volumetric",
      "rate_hz": 30,
      "dims": [1, 64, 64, 64],
      "voxel_um": [15.0, 15.0, 10.0],
      "min_confidence": 0.80
    },
    {
      "slot_id": 1,
      "driver_id": "stereo_rgbd_cv",
      "rate_hz": 120,
      "min_confidence": 0.85
    }
  ],
  "ai_container": {
    "onnx_uri": "models/micro_unet3d_64.onnx",
    "onnx_sha256": "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e",
    "is_synthetic_benchmark_only": true,
    "customer_liability_signoff_id": "RUO-BENCHMARK-OCT-01"
  },
  "actuator_phys": [
    {
      "phy_id": 0,
      "driver_id": "xy2_100_galvo",
      "pacer_hz": 20000,
      "max_ch_c_counts": 32000
    }
  ],
  "fpga_bar0_safety": {
    "max_motion_um": 80,
    "min_sdf_floor_um": 75,
    "watchdog_timeout_ms": 10,
    "require_foot_pedal": true,
    "require_ecg_rwave_sync": false
  },
  "cockpit_ui": {
    "preflight_checks": [
      "Coaxial OCT Reference Arm Locked",
      "24V Mechanical Shutter Drop Verified (<6 ms)",
      "XY2-100 Differential Servo Ready",
      "Operator Laser Eyewear Confirmed"
    ]
  }
})JSON";
    }
    if (profile_id == "ultrasound_hifu_ablation") {
        return R"JSON({
  "profile_id": "ultrasound_hifu_ablation",
  "indication_id": "ultrasound_hifu_ablation",
  "display_name": "3D Ultrasound -> Phased-Array HIFU Oncology Rig",
  "badge": "US-HIFU",
  "schema_version": "2.0.0",
  "specialty": "Focused Ultrasound Solid-Tumor Ablation",
  "sensor_slots": [
    {
      "slot_id": 0,
      "driver_id": "ultrasound_3d_pa",
      "rate_hz": 30,
      "dims": [1, 64, 64, 64],
      "voxel_um": [150.0, 150.0, 150.0],
      "min_confidence": 0.80
    },
    {
      "slot_id": 1,
      "driver_id": "optical_tracker_6d",
      "rate_hz": 240,
      "min_confidence": 0.90
    }
  ],
  "ai_container": {
    "onnx_uri": "models/micro_unet3d_64.onnx",
    "onnx_sha256": "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e",
    "is_synthetic_benchmark_only": true,
    "customer_liability_signoff_id": "RUO-BENCHMARK-HIFU-01"
  },
  "actuator_phys": [
    {
      "phy_id": 1,
      "driver_id": "hifu_phased_array_spi",
      "pacer_hz": 25000,
      "max_ch_c_counts": 48000
    }
  ],
  "fpga_bar0_safety": {
    "max_motion_um": 150,
    "min_sdf_floor_um": 500,
    "watchdog_timeout_ms": 10,
    "require_foot_pedal": true,
    "require_ecg_rwave_sync": false
  },
  "cockpit_ui": {
    "preflight_checks": [
      "Acoustic Coupling Degassed Water Verified (<1.5 ppm O2)",
      "RF Phased-Array Crowbar Relay Dry-Run Verified (<2 us)",
      "6-DoF Optical Tracker Fiducial Lock Confirmed",
      "Transducer Acoustic Impedance Cone Coupled"
    ]
  }
})JSON";
    }
    if (profile_id == "fluorescence_robot_resection") {
        return R"JSON({
  "profile_id": "fluorescence_robot_resection",
  "indication_id": "fluorescence_robot_resection",
  "display_name": "Stereo RGB-D + 5-ALA Fluorescence -> 6-DoF Robot Wrist",
  "badge": "FL-ROBO",
  "schema_version": "2.0.0",
  "specialty": "Fluorescence-Guided Robotic Oncology",
  "sensor_slots": [
    {
      "slot_id": 0,
      "driver_id": "fluorescence_hyper",
      "rate_hz": 30,
      "dims": [1, 64, 64, 64],
      "voxel_um": [50.0, 50.0, 50.0],
      "min_confidence": 0.80
    },
    {
      "slot_id": 1,
      "driver_id": "stereo_rgbd_cv",
      "rate_hz": 120,
      "min_confidence": 0.85
    },
    {
      "slot_id": 2,
      "driver_id": "force_bio_telemetry",
      "rate_hz": 1000,
      "max_force_n": 2.5,
      "min_confidence": 0.90
    }
  ],
  "ai_container": {
    "onnx_uri": "models/micro_unet3d_64.onnx",
    "onnx_sha256": "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e",
    "is_synthetic_benchmark_only": true,
    "customer_liability_signoff_id": "RUO-BENCHMARK-ROBO-01"
  },
  "actuator_phys": [
    {
      "phy_id": 2,
      "driver_id": "robot_wrist_canfd",
      "pacer_hz": 5000,
      "max_ch_c_counts": 20000
    }
  ],
  "fpga_bar0_safety": {
    "max_motion_um": 120,
    "min_sdf_floor_um": 250,
    "watchdog_timeout_ms": 5,
    "require_foot_pedal": true,
    "require_ecg_rwave_sync": false
  },
  "cockpit_ui": {
    "preflight_checks": [
      "CAN-FD 5 Mbps Bus Sync & CRC Frame Check Verified",
      "24V Electromagnetic Wrist Brake Lock Verified",
      "6-DoF Distal Force/Torque Sensor Zeroed (<2.5 N Limit)",
      "405 nm 5-ALA Fluorescence Filter Interlock Confirmed"
    ]
  }
})JSON";
    }
    if (profile_id == "ivus_ecg_pulsed_field") {
        return R"JSON({
  "profile_id": "ivus_ecg_pulsed_field",
  "indication_id": "ivus_ecg_pulsed_field",
  "display_name": "Intraluminal IVUS/OCT + ECG -> IRE Pulsed-Field Ablation",
  "badge": "IRE-PFA",
  "schema_version": "2.0.0",
  "specialty": "Non-Thermal IRE & Pulsed-Field Oncology",
  "sensor_slots": [
    {
      "slot_id": 0,
      "driver_id": "oct_volumetric",
      "rate_hz": 60,
      "dims": [1, 64, 64, 64],
      "voxel_um": [25.0, 25.0, 20.0],
      "min_confidence": 0.82
    },
    {
      "slot_id": 1,
      "driver_id": "force_bio_telemetry",
      "rate_hz": 2000,
      "min_confidence": 0.90
    }
  ],
  "ai_container": {
    "onnx_uri": "models/micro_unet3d_64.onnx",
    "onnx_sha256": "17768d0e8cc3decd5ba14b4508b809906238c49cccaa2bbc6694fb690bfc8b1e",
    "is_synthetic_benchmark_only": true,
    "customer_liability_signoff_id": "RUO-BENCHMARK-IRE-01"
  },
  "actuator_phys": [
    {
      "phy_id": 4,
      "driver_id": "ire_hv_opto_gate",
      "pacer_hz": 10000,
      "max_ch_c_counts": 50000
    }
  ],
  "fpga_bar0_safety": {
    "max_motion_um": 100,
    "min_sdf_floor_um": 200,
    "watchdog_timeout_ms": 5,
    "require_foot_pedal": true,
    "require_ecg_rwave_sync": true
  },
  "cockpit_ui": {
    "preflight_checks": [
      "ECG R-Wave Refractory Trigger Lock Verified",
      "Bio-Impedance Arc Detector Continuity Passed",
      "HV Opto-Isolator Gate Self-Test Verified (<2 clks)",
      "Cardiac Gating & Neuromuscular Blockade Confirmed"
    ]
  }
})JSON";
    }
    return {};
}

const char* ProcedureProfileRunner::hazard_scenario_label(HazardScenario scenario) noexcept {
    switch (scenario) {
        case HazardScenario::SUPRATHRESHOLD_MOTION_OR_FORCE:
            return "H1_MOTION_FORCE_EXCURSION";
        case HazardScenario::ANATOMICAL_SDF_FLOOR_BREACH:
            return "H2_SDF_SAFETY_FLOOR_BREACH";
        case HazardScenario::SENSOR_CONFIDENCE_DROPOUT:
            return "H3_TRACKING_CONF_DROPOUT";
        case HazardScenario::BAR0_FRAME_PARITY_CORRUPTION:
            return "H4_BAR0_64B_PARITY_FAULT";
        case HazardScenario::MODALITY_SPECIFIC_HARDWARE_GATE:
            return "H5_MODALITY_SPECIFIC_GATE";
    }
    return "UNKNOWN_HAZARD";
}

const char* ProcedureProfileRunner::interlock_cause_label(HAL::InterlockCause cause) noexcept {
    switch (cause) {
        case HAL::InterlockCause::NONE:                 return "NONE";
        case HAL::InterlockCause::E_STOP_BUTTON:        return "E_STOP_BUTTON";
        case HAL::InterlockCause::MOTION_WATCHDOG:      return "MOTION_WATCHDOG";
        case HAL::InterlockCause::FOOT_PEDAL_RELEASE:   return "FOOT_PEDAL_RELEASE";
        case HAL::InterlockCause::WATCHDOG_TIMEOUT:     return "WATCHDOG_TIMEOUT";
        case HAL::InterlockCause::OPTICAL_FIBER_BREAK:  return "OPTICAL_FIBER_BREAK";
        case HAL::InterlockCause::GALVO_POSITION_ERROR: return "GALVO_POSITION_ERROR";
        case HAL::InterlockCause::SHUTTER_STUCK_OPEN:   return "SHUTTER_STUCK_OPEN";
        case HAL::InterlockCause::SDF_FLOOR_BREACH:     return "SDF_FLOOR_BREACH";
        case HAL::InterlockCause::FRAME_PARITY_ERROR:   return "FRAME_PARITY_ERROR";
        case HAL::InterlockCause::FIFO_UNDERRUN:        return "FIFO_UNDERRUN";
        case HAL::InterlockCause::ECG_WINDOW_VETO:      return "ECG_WINDOW_VETO";
    }
    return "UNKNOWN";
}

bool ProcedureProfileRunner::load_profile_json(const std::string& json_str, std::string& out_error) {
    profile_loaded_ = false;
    is_armed_ = false;

    JsonNode root{};
    ProfileJsonParser parser(json_str);
    if (!parser.parse(root, out_error) || !root.is_object()) {
        if (out_error.empty()) out_error = "Root JSON value must be an object";
        return false;
    }

    WorkstationProfileConfig cfg{};
    cfg.profile_id = root.get_str("profile_id");
    cfg.indication_id = root.get_str("indication_id", cfg.profile_id);
    cfg.display_name = root.get_str("display_name", cfg.profile_id);
    cfg.badge = root.get_str("badge", "SC-V2");
    cfg.schema_version = root.get_str("schema_version", "2.0.0");
    cfg.specialty = root.get_str("specialty");

    if (cfg.profile_id.empty()) {
        out_error = "Missing profile_id in WorkstationProfilePacket v2.0";
        return false;
    }

    const auto* slots_node = root.find("sensor_slots");
    if (!slots_node || !slots_node->is_array() || slots_node->arr_val.empty()) {
        out_error = "sensor_slots must be a non-empty array";
        return false;
    }
    for (const auto& s : slots_node->arr_val) {
        if (!s.is_object()) continue;
        ProfileSensorSlotConfig sc{};
        sc.slot_id = static_cast<uint8_t>(s.get_num("slot_id", 0.0));
        sc.driver_id = s.get_str("driver_id");
        sc.rate_hz = static_cast<uint32_t>(s.get_num("rate_hz", 30.0));
        sc.min_confidence = static_cast<float>(s.get_num("min_confidence", 0.80));
        sc.max_force_n = static_cast<float>(s.get_num("max_force_n", 0.0));

        if (const auto* dims_node = s.find("dims"); dims_node && dims_node->is_array()) {
            for (size_t i = 0; i < std::min<size_t>(4U, dims_node->arr_val.size()); ++i) {
                sc.dims[i] = static_cast<uint32_t>(dims_node->arr_val[i].num_val);
            }
        }
        if (const auto* vox_node = s.find("voxel_um"); vox_node && vox_node->is_array()) {
            for (size_t i = 0; i < std::min<size_t>(3U, vox_node->arr_val.size()); ++i) {
                sc.voxel_um[i] = static_cast<float>(vox_node->arr_val[i].num_val);
            }
        }
        if (const auto* cfg_obj = s.find("driver_config"); cfg_obj && cfg_obj->is_object()) {
            sc.driver_config_json = serialize_json_node(*cfg_obj);
        } else {
            sc.driver_config_json = s.get_str("driver_config_json", "{}");
        }
        cfg.sensor_slots.push_back(std::move(sc));
    }

    const auto* ai_node = root.find("ai_container");
    if (!ai_node || !ai_node->is_object()) {
        out_error = "Missing ai_container object";
        return false;
    }
    cfg.ai_container.onnx_uri = ai_node->get_str("onnx_uri");
    cfg.ai_container.onnx_sha256 = ai_node->get_str("onnx_sha256");
    cfg.ai_container.is_synthetic_benchmark_only = ai_node->get_bool("is_synthetic_benchmark_only", true);
    cfg.ai_container.customer_liability_signoff_id = ai_node->get_str("customer_liability_signoff_id");

    if (cfg.ai_container.onnx_uri.empty() || cfg.ai_container.onnx_sha256.size() != 64U) {
        out_error = "Invalid ai_container onnx_uri or 64-char onnx_sha256";
        return false;
    }

    const auto* phys_node = root.find("actuator_phys");
    if (!phys_node || !phys_node->is_array() || phys_node->arr_val.empty()) {
        out_error = "actuator_phys must be a non-empty array";
        return false;
    }
    for (const auto& p : phys_node->arr_val) {
        if (!p.is_object()) continue;
        ProfileActuatorPhyConfig pc{};
        pc.phy_id = static_cast<uint8_t>(p.get_num("phy_id", 0.0));
        pc.driver_id = p.get_str("driver_id");
        pc.pacer_hz = static_cast<uint32_t>(p.get_num("pacer_hz", 20000.0));
        pc.max_ch_c_counts = static_cast<uint16_t>(
            std::clamp(p.get_num("max_ch_c_counts", 32000.0), 0.0, 65535.0));
        if (const auto* cfg_obj = p.find("driver_config"); cfg_obj && cfg_obj->is_object()) {
            pc.driver_config_json = serialize_json_node(*cfg_obj);
        } else {
            pc.driver_config_json = p.get_str("driver_config_json", "{}");
        }
        cfg.actuator_phys.push_back(std::move(pc));
    }

    const auto* safety_node = root.find("fpga_bar0_safety");
    if (!safety_node || !safety_node->is_object()) {
        out_error = "Missing fpga_bar0_safety object";
        return false;
    }
    cfg.fpga_bar0_safety.max_motion_um = static_cast<uint32_t>(safety_node->get_num("max_motion_um", 80.0));
    double resolved_floor = safety_node->get_num("min_sdf_floor_um", 75.0);
    if (safety_node->find("safety_floor_um") != nullptr) {
        resolved_floor = safety_node->get_num("safety_floor_um", resolved_floor);
    }
    if (root.find("safety_floor_um") != nullptr) {
        resolved_floor = root.get_num("safety_floor_um", resolved_floor);
    } else if (const auto* sa_node = root.find("safety_ablation"); sa_node && sa_node->is_object()) {
        if (sa_node->find("stromal_cushion_um") != nullptr) {
            resolved_floor = sa_node->get_num("stromal_cushion_um", resolved_floor);
        }
    }
    cfg.fpga_bar0_safety.min_sdf_floor_um = static_cast<uint32_t>(std::max(1.0, resolved_floor));
    cfg.fpga_bar0_safety.watchdog_timeout_ms = static_cast<uint32_t>(safety_node->get_num("watchdog_timeout_ms", 10.0));
    cfg.fpga_bar0_safety.require_foot_pedal = safety_node->get_bool("require_foot_pedal", true);
    cfg.fpga_bar0_safety.require_ecg_rwave_sync = safety_node->get_bool("require_ecg_rwave_sync", false);

    if (const auto* ui_node = root.find("cockpit_ui"); ui_node && ui_node->is_object()) {
        if (const auto* checks = ui_node->find("preflight_checks"); checks && checks->is_array()) {
            for (const auto& c : checks->arr_val) {
                if (c.is_string()) cfg.preflight_checks.push_back(c.str_val);
            }
        }
    }

    profile_ = std::move(cfg);
    profile_loaded_ = true;
    out_error.clear();
    return true;
}

bool ProcedureProfileRunner::load_profile_file(const std::string& file_path, std::string& out_error) {
    std::ifstream in(file_path, std::ios::binary);
    if (!in.is_open()) {
        out_error = "Unable to open profile file: " + file_path;
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    if (!load_profile_json(ss.str(), out_error)) {
        return false;
    }
    profile_.loaded_from_disk = true;
    profile_.source_path = file_path;
    return true;
}

bool ProcedureProfileRunner::load_canonical_profile(const std::string& profile_id, std::string& out_error) {
    std::vector<std::string> disk_candidates;
#ifdef SURGICAL_CORE_ROOT_DIR_STR
    disk_candidates.push_back(
        std::string(SURGICAL_CORE_ROOT_DIR_STR) + "/../surgical_admin_workstation/profiles/" + profile_id + ".json");
#endif
    disk_candidates.push_back("../surgical_admin_workstation/profiles/" + profile_id + ".json");
    disk_candidates.push_back("../../surgical_admin_workstation/profiles/" + profile_id + ".json");
    disk_candidates.push_back("/Users/jeffboggs/surgical_admin_workstation/profiles/" + profile_id + ".json");

    for (const auto& cand : disk_candidates) {
        std::error_code ec;
        if (std::filesystem::exists(cand, ec) && std::filesystem::is_regular_file(cand, ec)) {
            const std::string canon = std::filesystem::canonical(cand, ec).string();
            return load_profile_file(canon.empty() ? cand : canon, out_error);
        }
    }

    const std::string embedded = embedded_canonical_profile_json(profile_id);
    if (embedded.empty()) {
        out_error = "Unknown canonical profile_id: " + profile_id;
        return false;
    }
    if (!load_profile_json(embedded, out_error)) {
        return false;
    }
    profile_.loaded_from_disk = false;
    profile_.source_path = "embedded://" + profile_id;
    return true;
}

bool ProcedureProfileRunner::configure_and_arm(std::string& out_error) {
    is_armed_ = false;
    if (!profile_loaded_) {
        out_error = "No WorkstationProfilePacket v2.0 loaded";
        return false;
    }

    // 1. Cryptographic ONNX Container Signing & Bright-Line Arming Guard
    arming_report_ = ArmingValidationReport{};
    arming_report_.resolved_onnx_path = resolve_onnx_disk_path(profile_.ai_container.onnx_uri);
    arming_report_.computed_sha256_hex =
        AI::OnnxContainerGuard::compute_file_sha256_hex(arming_report_.resolved_onnx_path);

    AI::OnnxContainerManifest manifest{};
    manifest.onnx_path = arming_report_.resolved_onnx_path;
    manifest.expected_sha256_hex = profile_.ai_container.onnx_sha256;
    manifest.is_synthetic_benchmark_only = profile_.ai_container.is_synthetic_benchmark_only;
    manifest.customer_signoff_id = profile_.ai_container.customer_liability_signoff_id;

    if (!verified_tech_pubkey_pem_.empty() && !verified_tech_sig_hex_.empty()) {
        arming_report_.technician_pubkey_pem = verified_tech_pubkey_pem_;
        arming_report_.technician_ecdsa_sig_hex = verified_tech_sig_hex_;
        manifest.technician_cert_pem = verified_tech_cert_pem_;
        manifest.technician_pubkey_pem = verified_tech_pubkey_pem_;
        manifest.technician_ecdsa_sig_hex = verified_tech_sig_hex_;
    } else {
        std::string tech_priv_pem;
        if (!AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(
                tech_priv_pem, arming_report_.technician_pubkey_pem)) {
            out_error = "Failed to generate ECDSA P-256 technician keypair";
            return false;
        }
        arming_report_.technician_ecdsa_sig_hex = AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
            profile_.ai_container.onnx_sha256,
            profile_.ai_container.customer_liability_signoff_id,
            tech_priv_pem);
        manifest.technician_pubkey_pem = arming_report_.technician_pubkey_pem;
        manifest.technician_ecdsa_sig_hex = arming_report_.technician_ecdsa_sig_hex;
    }

    const auto hil_validation = AI::OnnxContainerGuard::validate_and_load_for_arming(
        manifest, AI::ExecutionTargetMode::VIRTUAL_HIL);
    arming_report_.virtual_hil_armed = hil_validation.allowed;
    arming_report_.virtual_hil_reason = hil_validation.reason;
    if (!hil_validation.computed_sha256_hex.empty()) {
        arming_report_.computed_sha256_hex = hil_validation.computed_sha256_hex;
    }
    if (!arming_report_.virtual_hil_armed || !hil_validation.verified_model_bytes) {
        out_error = "VIRTUAL_HIL arming validation failed: " + arming_report_.virtual_hil_reason;
        return false;
    }

    const bool silicon_allowed = AI::OnnxContainerGuard::validate_for_arming(
        manifest, AI::ExecutionTargetMode::PHYSICAL_SILICON, arming_report_.physical_silicon_reason);
    if (manifest.is_synthetic_benchmark_only) {
        arming_report_.physical_silicon_vetoed =
            (!silicon_allowed &&
             arming_report_.physical_silicon_reason == AI::OnnxContainerGuard::kSyntheticSiliconVetoMsg);
        if (!arming_report_.physical_silicon_vetoed) {
            out_error = "Bright-line PHYSICAL_SILICON synthetic ONNX lockout failed to trigger";
            return false;
        }
    }

    // 2. Construct & Register All Profile Sensor Slots in SensorMultiplexerRing
    impl_->sensor_ring.reset();
    impl_->sensor_twins.clear();
    impl_->required_min_confidence = 0.0f;
    impl_->max_allowed_force_n = 0.0f;

    std::array<float, 3> primary_voxel_um{39.0f, 39.0f, 15.0f};
    bool found_volumetric_pitch = false;

    for (const auto& slot : profile_.sensor_slots) {
        std::shared_ptr<HAL::ISensorDriver> drv = create_sensor_twin_for_slot(slot);
        std::shared_ptr<HAL::IVirtualSensorTwin> twin =
            std::dynamic_pointer_cast<HAL::IVirtualSensorTwin>(drv);
        if (!drv) {
            drv = HAL::HalDriverRegistry::instance().create_sensor_driver(
                slot.driver_id, slot.driver_config_json);
        }
        if (!drv) {
            out_error = "Unsupported sensor driver_id: " + slot.driver_id;
            return false;
        }
        if (!impl_->sensor_ring.register_sensor(slot.slot_id, drv)) {
            out_error = "Failed to register sensor slot " + std::to_string(slot.slot_id);
            return false;
        }
        if (drv->is_volumetric() && !found_volumetric_pitch) {
            primary_voxel_um = slot.voxel_um;
            found_volumetric_pitch = true;
        }
        impl_->required_min_confidence = std::max(impl_->required_min_confidence, slot.min_confidence);
        if (slot.max_force_n > 0.0f) {
            impl_->max_allowed_force_n = slot.max_force_n;
        }
        if (twin) {
            impl_->sensor_twins.push_back(std::move(twin));
        }
    }

    // 3. Bind Active Multi-PHY Actuator Driver & Optional 6/7-DoF Robot Arm Driver
    const auto& primary_phy = profile_.actuator_phys.front();
    impl_->actuator_driver = create_actuator_driver_for_phy(primary_phy);
    const bool registry_has_arm =
        HAL::HalDriverRegistry::instance().has_robot_arm_driver(primary_phy.driver_id);
    if (!impl_->actuator_driver && registry_has_arm) {
        impl_->actuator_driver = std::make_unique<HAL::RobotCanFdActuatorDriver>();
    }
    if (!impl_->actuator_driver) {
        out_error = "Unsupported actuator driver_id: " + primary_phy.driver_id;
        return false;
    }
    if (!impl_->robot_arm_attached && registry_has_arm) {
        auto arm_drv = HAL::HalDriverRegistry::instance().create_robot_arm_driver(
            primary_phy.driver_id, primary_phy.driver_config_json);
        if (!arm_drv || !arm_drv->connect()) {
            out_error = "Failed to connect robot arm driver: " + primary_phy.driver_id;
            return false;
        }
        (void)arm_drv->enable_servo();
        impl_->robot_arm_driver = std::move(arm_drv);
    }

    // Bind the FPGA BAR0 backend: injected bus is reused; otherwise a fresh default backend per arm
    // (VerilatorFPGABus RTL when SURGICAL_CORE_HAS_VERILATOR, else VirtualFPGABus).
    if (!impl_->fpga_bus_injected || !impl_->fpga_bus) {
        impl_->fpga_bus = make_fpga_bus(impl_->fpga_backend_pref);
        impl_->fpga_bus_injected = false;
    }
    if (!impl_->fpga_bus) {
        out_error = "Failed to create FPGA BAR0 backend";
        return false;
    }
    impl_->pacer_cycles = (primary_phy.pacer_hz > 0U && 100'000'000U >= primary_phy.pacer_hz)
        ? (100'000'000U / primary_phy.pacer_hz)
        : 5000U;

    // 4. Initialize Real 3D ONNX Inference Engine Zero-Copy from Verified In-Memory Buffer (No TOCTOU)
    AI::ModelConfig ai_cfg{};
    ai_cfg.backend = AI::BackendType::ONNX_RUNTIME;
    ai_cfg.model_file_path = arming_report_.resolved_onnx_path;
    ai_cfg.allow_heuristic_fallback = false;
    ai_cfg.window_size_x = 64U;
    ai_cfg.window_size_y = 64U;
    ai_cfg.window_size_z = 64U;
    ai_cfg.probability_threshold = 0.50f;
    ai_cfg.safety_buffer_margin_um = static_cast<float>(profile_.fpga_bar0_safety.min_sdf_floor_um);

    impl_->onnx_engine = std::make_unique<AI::ONNXInferenceEngine>(ai_cfg);
    if (!impl_->onnx_engine->initialize_from_verified_buffer(hil_validation.verified_model_bytes) ||
        !impl_->onnx_engine->is_model_loaded()) {
        out_error = "Failed to initialize ONNX session from verified container buffer: " +
                    arming_report_.resolved_onnx_path;
        return false;
    }

#if defined(SC_ENABLE_TENSORRT)
    // Prefer hardware CUDA/TensorRT (FP16 + cudaGraph) when built with SC_ENABLE_TENSORRT on GPU hosts.
    {
        AI::ModelConfig trt_cfg = ai_cfg;
        trt_cfg.backend = AI::BackendType::TENSORRT_CUDA;
        trt_cfg.precision = AI::Precision::FP16;
        std::string engine_path = arming_report_.resolved_onnx_path;
        const size_t ext_pos = engine_path.rfind(".onnx");
        if (ext_pos != std::string::npos && ext_pos + 5U == engine_path.size()) {
            engine_path.replace(ext_pos, 5U, ".engine");
        } else {
            engine_path += ".plan";
        }
        for (size_t p = engine_path.find(".onnx"); p != std::string::npos; p = engine_path.find(".onnx")) {
            engine_path.replace(p, 5U, "_plan");
        }
        trt_cfg.engine_cache_path = std::move(engine_path);
        auto candidate_trt = std::make_unique<AI::TensorRTInferenceEngine>(trt_cfg);
        if (candidate_trt->is_hardware_accelerated()) {
            impl_->trt_engine = std::move(candidate_trt);
        } else {
            impl_->trt_engine.reset();
        }
    }
#else
    impl_->trt_engine.reset();
#endif

    // 5. Initialize 3D SE(3) SpatialRegistrationEngine (AX = XB Hand-Eye Calibration) & 20 kHz Trajectory Planner
    auto make_rot_trans = [](char axis, float angle_rad, float tx, float ty, float tz) {
        Registration::Matrix4x4f M = Registration::Matrix4x4f::identity();
        const float c = std::cos(angle_rad);
        const float s = std::sin(angle_rad);
        if (axis == 'x') {
            M.m[5] = c;  M.m[6]  = -s;
            M.m[9] = s;  M.m[10] =  c;
        } else if (axis == 'y') {
            M.m[0] =  c; M.m[2]  = s;
            M.m[8] = -s; M.m[10] = c;
        } else {
            M.m[0] = c;  M.m[1] = -s;
            M.m[4] = s;  M.m[5] =  c;
        }
        M.m[3] = tx;
        M.m[7] = ty;
        M.m[11] = tz;
        return M;
    };

    const Registration::Matrix4x4f X_actuator_to_world =
        impl_->has_custom_world_to_actuator
            ? impl_->custom_world_to_actuator.inverse_rigid()
            : Registration::Matrix4x4f::identity();
    const Registration::Matrix4x4f X_world_to_actuator = X_actuator_to_world.inverse_rigid();

    const std::vector<Registration::Matrix4x4f> B_laser_motions = {
        make_rot_trans('x', 0.35f,  4.0f, -1.0f,  0.5f),
        make_rot_trans('y', 0.32f, -2.0f,  5.0f,  1.0f),
        make_rot_trans('z', 0.38f,  1.5f,  2.5f, -3.0f)
    };
    std::vector<Registration::Matrix4x4f> A_world_motions;
    A_world_motions.reserve(B_laser_motions.size());
    for (const auto& B : B_laser_motions) {
        A_world_motions.push_back(X_actuator_to_world * B * X_world_to_actuator);
    }

    impl_->registration_engine.set_synthetic_respiration_enabled(false);
    const auto hand_eye_res = impl_->registration_engine.calibrate_hand_eye(A_world_motions, B_laser_motions);
    if (!hand_eye_res.converged) {
        out_error = "Hand-Eye SE(3) calibration failed to converge during arming";
        return false;
    }
    if (impl_->has_custom_world_to_actuator) {
        impl_->registration_engine.set_world_to_actuator_transform(impl_->custom_world_to_actuator);
    }

    impl_->f_theta_compensator = std::make_shared<Ablation::FThetaCompensator>();
    impl_->trajectory_planner = std::make_unique<Ablation::GalvoTrajectoryPlanner>(impl_->f_theta_compensator);
    impl_->trajectory_waypoints_mm.reserve(4U);
    impl_->planned_trajectory.reserve(512U);
    impl_->has_prev_actuator_target = false;
    if (!impl_->has_custom_max_reg_error) {
        impl_->max_registration_error_um = static_cast<float>(profile_.fpga_bar0_safety.max_motion_um);
    }

    impl_->svo_volume = std::make_unique<Reconstruction::SVOVolume>(
        64U, 64U, 64U,
        Reconstruction::Vec3f{primary_voxel_um[0], primary_voxel_um[1], primary_voxel_um[2]});
    impl_->prob_map.reset_dimensions(
        64U, 64U, 64U,
        AI::Vec3f{primary_voxel_um[0], primary_voxel_um[1], primary_voxel_um[2]});
    impl_->tumor_mesh.vertices.reserve(4096U);
    impl_->tumor_mesh.indices.reserve(12288U);
    impl_->clearance_calc = std::make_unique<AI::MarginClearanceCalculator>(ai_cfg);

    // Start multi-modal sensors right before BAR0 arming so ONNX compilation time does not
    // consume the 50 ms SensorMultiplexerRing initial staleness window.
    if (!impl_->sensor_ring.start_all()) {
        out_error = "Failed to start multi-modal sensor slots";
        return false;
    }

    if (!rearm_bar0_nominal()) {
        out_error = std::string("Failed to arm ") + impl_->fpga_bus->backend_name() + " BAR0 safety registers";
        return false;
    }

    is_armed_ = true;
    out_error.clear();
    return true;
}

bool ProcedureProfileRunner::rearm_bar0_nominal() {
    if (!impl_->fpga_bus || !impl_->actuator_driver || profile_.actuator_phys.empty()) {
        return false;
    }

    for (auto& twin : impl_->sensor_twins) {
        twin->clear_fault_injections();
    }
    impl_->registration_engine.reset_motion_interlock();
    impl_->injected_registration_residual_um = 0.0f;
    impl_->has_prev_actuator_target = false;
    impl_->last_kinematics.registration_veto_triggered = false;

    auto& fpga = *impl_->fpga_bus;
    fpga.set_watchdog_timeout_ms(250U);
    restore_physical_safety_loop();

    // Disarm and flush any stale frames before re-arming (no frame may survive a prior trip)
    fpga.write_reg32(HAL::FPGARegisters::REG_SYSTEM_CONTROL, 0U);
    fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_CTRL, 0x1U);

    const uint32_t floor_um = profile_.fpga_bar0_safety.min_sdf_floor_um;
    const uint32_t safe_initial_sdf_um = std::max<uint32_t>(floor_um * 3U, 2000U);
    fpga.write_reg32(HAL::FPGARegisters::REG_MIN_SDF_UM, safe_initial_sdf_um);
    fpga.write_reg32(HAL::FPGARegisters::REG_MOTION_DISPLACEMENT_UM, 0U);

    if (!fpga.reset_interlock()) {
        return false;
    }

    const auto& primary_phy = profile_.actuator_phys.front();
    impl_->actuator_driver->configure_fpga_channel(fpga, true, 100'000'000U);
    fpga.write_reg32(HAL::FPGARegisters::REG_PACER_CYCLES, impl_->pacer_cycles);

    // Enable active PHY bit + bit 30 (UnderrunCheckEn) + bit 31 (ParityCheckEn)
    const uint32_t phy_mask = (1U << primary_phy.phy_id) | 0x40000000U | 0x80000000U;
    fpga.write_reg32(HAL::FPGARegisters::REG_ACTIVE_PHY_MASK, phy_mask);

    fpga.write_reg32(HAL::FPGARegisters::REG_MOTION_LIMIT_UM, profile_.fpga_bar0_safety.max_motion_um);
    fpga.write_reg32(HAL::FPGARegisters::REG_SAFETY_FLOOR_UM, floor_um);

    // Pre-roll one safe slew frame (actuation gate closed, valid even parity) so the RTL pacer's
    // real-time underrun check is never starved between arming and the first closed-loop frame.
    {
        const HAL::PackedActuatorFrame preroll =
            impl_->actuator_driver->pack_setpoint(build_nominal_setpoint(impl_->loop_seq++, /*gate_open=*/false));
        fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_PUSH_LO, preroll.lo());
        fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_PUSH_HI, preroll.hi());
    }

    // Arm BAR0 master control (Master Arm | Actuation Enable | ParityCheckEn), Shutter & Stage-1 Electronic Gate
    fpga.write_reg32(HAL::FPGARegisters::REG_SYSTEM_CONTROL, 0x0BU);
    fpga.write_reg32(HAL::FPGARegisters::REG_SHUTTER_STATE,
                     static_cast<uint32_t>(HAL::ShutterState::OPEN_FIRING));
    fpga.write_reg32(HAL::FPGARegisters::REG_AOM_RF_STATE,
                     static_cast<uint32_t>(HAL::AomGateState::ACTIVE_PULSING));
    fpga.feed_watchdog(monotonic_now_ns());

    return fpga.get_interlock_status().is_cleared;
}

HAL::ActuatorSetpoint ProcedureProfileRunner::build_nominal_setpoint(
    uint32_t tick_idx,
    bool gate_open) const noexcept
{
    const auto& phy = profile_.actuator_phys.front();
    const float phase = static_cast<float>(tick_idx) * 0.25f;
    HAL::ActuatorSetpoint sp{};

    switch (static_cast<HAL::ActuatorPhyId>(phy.phy_id)) {
        case HAL::ActuatorPhyId::XY2_100:
            sp = HAL::Xy2GalvoActuatorDriver::make_optical_setpoint(
                650.0f * std::cos(phase), 650.0f * std::sin(phase), 12.5f, gate_open);
            break;
        case HAL::ActuatorPhyId::HIFU_SPI:
            sp = HAL::HifuSpiActuatorDriver::make_focal_setpoint(
                4.0f * std::cos(phase), 4.0f * std::sin(phase), 85.0f, gate_open);
            break;
        case HAL::ActuatorPhyId::ROBOT_CANFD:
            sp = HAL::RobotCanFdActuatorDriver::make_velocity_setpoint(
                3.5f * std::cos(phase), 3.5f * std::sin(phase), 0.8f, gate_open);
            break;
        case HAL::ActuatorPhyId::PIEZO_DAC:
            sp = HAL::PiezoDacActuatorDriver::make_stage_setpoint(
                100.0f, 100.0f, 25.0f, gate_open);
            break;
        case HAL::ActuatorPhyId::IRE_HV:
            sp = HAL::IreHvActuatorDriver::make_pulse_setpoint(
                0x000FU, 20U, 2400U, gate_open);
            break;
        default:
            sp.actuation_gate = gate_open;
            sp.ch_c = 1000U;
            break;
    }

    if (sp.ch_c > phy.max_ch_c_counts) {
        sp.ch_c = phy.max_ch_c_counts;
    }
    return sp;
}

bool ProcedureProfileRunner::execute_single_closed_loop_tick(
    double& out_loop_ms,
    double& out_onnx_ms,
    int32_t& out_min_sdf_um)
{
    const auto t_loop_start = std::chrono::steady_clock::now();
    auto& fpga = *impl_->fpga_bus;
    const auto& primary_phy = profile_.actuator_phys.front();

    // 1. Multi-Modal Sensor Ring Poll & Zero-Copy Snapshot Fusion
    const uint32_t ingested = impl_->sensor_ring.poll_and_fuse_tick();
    const auto snap = impl_->sensor_ring.get_fused_snapshot();
    if (ingested == 0U || !snap.has_volumetric_frame || snap.primary_volume.zero_copy_data_ptr == nullptr) {
        if (snap.has_stale_critical_sensor) {
            if (fpga.get_interlock_status().is_cleared) {
                fpga.trip_interlock(HAL::InterlockCause::OPTICAL_FIBER_BREAK);
            }
            const auto ilock = fpga.get_interlock_status();
            const uint64_t now_ns = monotonic_now_ns();
            if (impl_->robot_arm_driver && impl_->robot_arm_driver->is_connected()) {
                impl_->arm_cmd_scratch.command_timestamp_ns = now_ns;
                impl_->arm_cmd_scratch.seq_id = static_cast<uint64_t>(impl_->loop_seq + 1U);
                impl_->arm_cmd_scratch.dof = impl_->robot_arm_driver->dof();
                impl_->arm_cmd_scratch.mode = Robotics::RobotControlMode::HoldPosition;
                impl_->arm_cmd_scratch.safety_gate = false;
                (void)impl_->robot_arm_driver->send_command(impl_->arm_cmd_scratch);
            }
            if (!impl_->telemetry_sinks.empty()) {
                auto& st = impl_->telem_status_scratch;
                st.timestamp_ns = now_ns;
                st.frame_seq = static_cast<uint64_t>(impl_->loop_seq);
                st.interlock_cause = ilock.active_fault;
                st.interlock_cleared = ilock.is_cleared;
                st.has_stale_sensor = true;
                st.stale_slot_mask = snap.stale_slot_mask;
                st.min_tracking_confidence = snap.min_tracking_confidence;
                std::snprintf(st.status_message.data(), st.status_message.size(), "STALE_SENSOR_VETO");
                for (auto& sink : impl_->telemetry_sinks) {
                    if (sink && sink->is_running()) {
                        (void)sink->publish_status(st);
                    }
                }
            }
        }
        return false;
    }

    // Check tracking confidence gate & sensor staleness watchdog
    if (snap.has_stale_critical_sensor || snap.min_tracking_confidence < impl_->required_min_confidence) {
        fpga.trip_interlock(HAL::InterlockCause::OPTICAL_FIBER_BREAK);
    }

    // Propagate cardiac ECG R-wave window state when required
    if (profile_.fpga_bar0_safety.require_ecg_rwave_sync) {
        fpga.set_ecg_rwave_window_ok(snap.ecg_rwave_in_window);
    }

    // Propagate fused 3D displacement / distal contact force excursion to BAR0 hardware comparator
    uint32_t disp_um = static_cast<uint32_t>(std::lround(std::max(0.0f, snap.fused_displacement_norm_um)));
    if (impl_->max_allowed_force_n > 0.0f && snap.peak_force_newtons > impl_->max_allowed_force_n) {
        disp_um = std::max<uint32_t>(disp_um, profile_.fpga_bar0_safety.max_motion_um + 40U);
    }
    fpga.write_reg32(HAL::FPGARegisters::REG_MOTION_DISPLACEMENT_UM, disp_um);

    // 2. Real 3D ONNX Neural Segmentation (micro_unet3d_64.onnx) + 3D d_SDF Margin Clearance
    constexpr uint32_t kDim = 64U;
    const auto* raw_slab = static_cast<const float*>(snap.primary_volume.zero_copy_data_ptr);
    float* svo_dst = impl_->svo_volume->data();
    const auto pitch = impl_->svo_volume->pitch_um();

    uint32_t min_critical_floor_z = 48U;
    uint32_t max_target_pathology_z = 27U;
    bool found_floor = false;
    bool found_target = false;

    for (uint32_t z = 0; z < kDim; ++z) {
        for (uint32_t y = 0; y < kDim; ++y) {
            const size_t src_row = (static_cast<size_t>(z) * kDim + y) * kDim;
            const size_t dst_row = (static_cast<size_t>(y) * kDim + z) * kDim;
            for (uint32_t x = 0; x < kDim; ++x) {
                const float v = raw_slab[src_row + x];
                if (z >= 42U && v >= 0.94f) {
                    if (!found_floor || z < min_critical_floor_z) {
                        min_critical_floor_z = z;
                        found_floor = true;
                    }
                    // Mask deep organ-at-risk floor to stromal baseline in tumor-target input tensor
                    svo_dst[dst_row + x] = 20.0f;
                } else {
                    if (z >= 8U && z < 42U && v >= 0.78f) {
                        if (!found_target || z > max_target_pathology_z) {
                            max_target_pathology_z = z;
                            found_target = true;
                        }
                    }
                    svo_dst[dst_row + x] = v * 85.0f;
                }
            }
        }
    }

    const auto t_onnx_start = std::chrono::steady_clock::now();
    AI::ISegmentationEngine* seg_engine = impl_->active_seg_engine();
    const bool seg_ok = seg_engine && seg_engine->segment_volume(*impl_->svo_volume, impl_->prob_map);
    const auto t_onnx_end = std::chrono::steady_clock::now();
    if (!seg_ok) {
        return false;
    }
    out_onnx_ms = std::chrono::duration<double, std::milli>(t_onnx_end - t_onnx_start).count();

    // Suppress 2-voxel conv3d padding boundary ring & deep floor slab before Marching Cubes extraction
    float* probs = impl_->prob_map.probabilities();
    for (uint32_t y = 0; y < kDim; ++y) {
        for (uint32_t z = 0; z < kDim; ++z) {
            const size_t row = (static_cast<size_t>(y) * kDim + z) * kDim;
            const bool border_yz = (y < 3U || y >= 61U || z < 3U || z >= 41U);
            if (border_yz) {
                std::fill(probs + row, probs + row + kDim, 0.0f);
            } else {
                probs[row + 0] = 0.0f;
                probs[row + 1] = 0.0f;
                probs[row + 2] = 0.0f;
                probs[row + 61] = 0.0f;
                probs[row + 62] = 0.0f;
                probs[row + 63] = 0.0f;
            }
        }
    }

    impl_->tumor_mesh.clear();
    if (AI::ISegmentationEngine* seg_engine = impl_->active_seg_engine()) {
        seg_engine->extract_margin_mesh(impl_->prob_map, impl_->tumor_mesh);
    }

    const float field_radius_um = 32.0f * pitch.x;
    const float critical_floor_z_um = static_cast<float>(min_critical_floor_z) * pitch.z;
    impl_->clearance_calc->calculate_clearance(
        impl_->tumor_mesh, field_radius_um, critical_floor_z_um, impl_->clearance_report);

    const float anatomical_gap_um =
        (static_cast<float>(min_critical_floor_z) - static_cast<float>(max_target_pathology_z)) * pitch.z;
    float resolved_sdf_um = anatomical_gap_um;
    if (!impl_->tumor_mesh.vertices.empty() &&
        impl_->clearance_report.overall_min_clearance_um > 0.0f &&
        impl_->clearance_report.overall_min_clearance_um < field_radius_um) {
        resolved_sdf_um = std::min(impl_->clearance_report.overall_min_clearance_um, anatomical_gap_um);
    }

    out_min_sdf_um = static_cast<int32_t>(std::lround(resolved_sdf_um));
    fpga.write_reg32(HAL::FPGARegisters::REG_MIN_SDF_UM, static_cast<uint32_t>(out_min_sdf_um));

    // 3. True 3D SE(3) Spatial Registration (T_sensor_to_world x T_world_to_actuator) & Trajectory Planning
    const float half_span_x_um = 32.0f * pitch.x;
    const float half_span_y_um = 32.0f * pitch.y;
    float centroid_x_um = half_span_x_um;
    float centroid_y_um = half_span_y_um;
    float centroid_z_um = 20.0f * pitch.z;
    const bool has_segmented_target = !impl_->tumor_mesh.vertices.empty();

    if (has_segmented_target) {
        double sx = 0.0;
        double sy = 0.0;
        double sz = 0.0;
        for (const auto& v : impl_->tumor_mesh.vertices) {
            sx += static_cast<double>(v.pos.x);
            sy += static_cast<double>(v.pos.y);
            sz += static_cast<double>(v.pos.z);
        }
        const double inv_n = 1.0 / static_cast<double>(impl_->tumor_mesh.vertices.size());
        centroid_x_um = static_cast<float>(sx * inv_n);
        centroid_y_um = static_cast<float>(sy * inv_n);
        centroid_z_um = static_cast<float>(sz * inv_n);
    } else {
        double w_sum = 0.0;
        double wx = 0.0;
        double wy = 0.0;
        double wz = 0.0;
        for (uint32_t y = 3U; y < 61U; ++y) {
            for (uint32_t z = 3U; z < 41U; ++z) {
                const size_t row = (static_cast<size_t>(y) * kDim + z) * kDim;
                for (uint32_t x = 3U; x < 61U; ++x) {
                    const float p = probs[row + x];
                    if (p >= 0.50f) {
                        const double w = static_cast<double>(p);
                        w_sum += w;
                        wx += w * static_cast<double>(x) * static_cast<double>(pitch.x);
                        wy += w * static_cast<double>(y) * static_cast<double>(pitch.y);
                        wz += w * static_cast<double>(z) * static_cast<double>(pitch.z);
                    }
                }
            }
        }
        if (w_sum > 0.0) {
            centroid_x_um = static_cast<float>(wx / w_sum);
            centroid_y_um = static_cast<float>(wy / w_sum);
            centroid_z_um = static_cast<float>(wz / w_sum);
        }
    }

    const Registration::Point3D p_sensor_mm{
        (centroid_x_um - half_span_x_um) * 1.0e-3f,
        (centroid_y_um - half_span_y_um) * 1.0e-3f,
        centroid_z_um * 1.0e-3f
    };

    Registration::Matrix4x4f T_sensor_to_world{};
    std::copy(
        std::begin(snap.primary_volume.T_sensor_to_world),
        std::end(snap.primary_volume.T_sensor_to_world),
        T_sensor_to_world.m.begin());

    HAL::StereoFrameView track_view{};
    track_view.frame_index  = snap.primary_volume.frame_seq;
    track_view.timestamp_ns = snap.latest_timestamp_ns;
    track_view.pose_x_mm    = snap.fused_pose_delta_um[0] * 1.0e-3f;
    track_view.pose_y_mm    = snap.fused_pose_delta_um[1] * 1.0e-3f;
    track_view.pose_z_mm    = snap.fused_pose_delta_um[2] * 1.0e-3f;
    (void)impl_->registration_engine.update_tracking_frame(track_view);

    const float live_reg_residual_um = std::max(
        impl_->registration_engine.get_telemetry().tracking_error_um,
        impl_->injected_registration_residual_um);
    bool reg_veto = false;
    if (live_reg_residual_um > impl_->max_registration_error_um) {
        reg_veto = true;
        if (fpga.get_interlock_status().is_cleared) {
            fpga.trip_interlock(HAL::InterlockCause::GALVO_POSITION_ERROR);
        }
    }

    Registration::Point3D p_world_mm{};
    const Registration::Point3D p_actuator_mm =
        impl_->registration_engine.transform_sensor_to_actuator_se3(p_sensor_mm, T_sensor_to_world, &p_world_mm);

    const std::array<float, 3> target_act_arr{p_actuator_mm.x, p_actuator_mm.y, p_actuator_mm.z};
    std::array<float, 3> clamped_act_arr{0.0f, 0.0f, 0.0f};
    bool was_clamped = false;

    (void)impl_->loop_seq++;
    const HAL::ActuatorSetpoint sp = compute_se3_closed_loop_setpoint(
        target_act_arr,
        /*gate_open=*/!reg_veto,
        /*has_positive_margin=*/has_segmented_target,
        /*ecg_window_ok=*/snap.ecg_rwave_in_window,
        clamped_act_arr,
        was_clamped);

    // 4. Multi-PHY 64-Bit Even-Parity Actuation Push into BAR0
    bool pushed = false;
    double pacer_sync_ms = 0.0;
    if (fpga.get_interlock_status().is_cleared) {
        pushed = impl_->actuator_driver->push_to_fpga(fpga, sp);
        if (pushed) {
            // Lock-step with the hardware pacer: the frame is launched into its PHY before the next tick.
            // On silicon the FIFO decouples host and pacer, so this hardware wait (simulated RTL clock
            // cycles on VerilatorFPGABus) is reported separately and excluded from host loop latency.
            const auto t_sync_start = std::chrono::steady_clock::now();
            fpga.await_actuator_dispatch();
            pacer_sync_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_sync_start).count();
        }
        fpga.feed_watchdog(monotonic_now_ns());
    }
    impl_->last_pacer_sync_ms = pacer_sync_ms;

    const uint8_t packed_seq = static_cast<uint8_t>(
        ((impl_->actuator_driver->frames_pushed() > 0ULL)
             ? (impl_->actuator_driver->frames_pushed() - 1ULL)
             : 0ULL) & 0x3FULL);
    const HAL::PackedActuatorFrame packed_frame = HAL::ActuatorFramePacker::pack(
        static_cast<HAL::ActuatorPhyId>(primary_phy.phy_id),
        packed_seq,
        sp.ch_a,
        sp.ch_b,
        sp.ch_c,
        sp.actuation_gate,
        sp.is_positive_margin,
        sp.phy_submode);

    impl_->last_kinematics.target_centroid_sensor_mm = {p_sensor_mm.x, p_sensor_mm.y, p_sensor_mm.z};
    impl_->last_kinematics.min_sdf_vector_sensor_um  = {0.0f, 0.0f, resolved_sdf_um};
    impl_->last_kinematics.target_world_mm           = {p_world_mm.x, p_world_mm.y, p_world_mm.z};
    impl_->last_kinematics.target_actuator_mm        = target_act_arr;
    impl_->last_kinematics.clamped_actuator_mm       = clamped_act_arr;
    impl_->last_kinematics.registration_residual_um  = live_reg_residual_um;
    impl_->last_kinematics.max_registration_error_um = impl_->max_registration_error_um;
    impl_->last_kinematics.registration_veto_triggered = reg_veto;
    impl_->last_kinematics.workspace_clamped         = was_clamped;
    impl_->last_kinematics.last_setpoint             = sp;
    impl_->last_kinematics.last_packed_frame         = packed_frame;

    const auto t_loop_end = std::chrono::steady_clock::now();
    out_loop_ms = std::max(0.0,
        std::chrono::duration<double, std::milli>(t_loop_end - t_loop_start).count() - pacer_sync_ms);
    const uint32_t loop_us = static_cast<uint32_t>(out_loop_ms * 1000.0);

    // 5. Zero-PHI 64-Byte Hardware Flight Recorder Sample
    const uint64_t now_ns = monotonic_now_ns();
    impl_->rtl_clk_tick += impl_->pacer_cycles;
    impl_->blackbox.record_from_fpga(
        fpga,
        now_ns,
        impl_->rtl_clk_tick,
        sp.ch_a,
        sp.ch_b,
        pushed ? sp.ch_c : static_cast<uint16_t>(0U),
        primary_phy.phy_id,
        pushed ? static_cast<uint8_t>(1U) : static_cast<uint8_t>(0U),
        loop_us);

    // 6. Drive Attached 6/7-DoF Robot Arm & Publish Non-Blocking Telemetry Out
    const auto ilock = fpga.get_interlock_status();
    const bool arm_safety_gate =
        !reg_veto && ilock.is_cleared && !snap.has_stale_critical_sensor;

    if (impl_->robot_arm_driver && impl_->robot_arm_driver->is_connected()) {
        (void)impl_->robot_arm_driver->poll_state(impl_->arm_state_scratch);
        auto& cmd = impl_->arm_cmd_scratch;
        cmd.command_timestamp_ns = now_ns;
        cmd.seq_id = static_cast<uint64_t>(impl_->loop_seq);
        cmd.dof = impl_->robot_arm_driver->dof();
        cmd.mode = arm_safety_gate
            ? Robotics::RobotControlMode::CartesianPose
            : Robotics::RobotControlMode::HoldPosition;
        cmd.safety_gate = arm_safety_gate;
        cmd.T_target_base_ee = {
            1.0f, 0.0f, 0.0f, clamped_act_arr[0],
            0.0f, 1.0f, 0.0f, clamped_act_arr[1],
            0.0f, 0.0f, 1.0f, clamped_act_arr[2],
            0.0f, 0.0f, 0.0f, 1.0f
        };
        (void)impl_->robot_arm_driver->send_command(cmd);
    }

    if (!impl_->telemetry_sinks.empty()) {
        auto& tr = impl_->telem_transform_scratch;
        tr.timestamp_ns = now_ns;
        tr.frame_seq = static_cast<uint64_t>(impl_->loop_seq);
        tr.T_matrix = {
            1.0f, 0.0f, 0.0f, clamped_act_arr[0],
            0.0f, 1.0f, 0.0f, clamped_act_arr[1],
            0.0f, 0.0f, 1.0f, clamped_act_arr[2],
            0.0f, 0.0f, 0.0f, 1.0f
        };
        tr.target_world_mm = {p_world_mm.x, p_world_mm.y, p_world_mm.z};
        tr.clamped_actuator_mm = clamped_act_arr;
        if (impl_->robot_arm_driver && impl_->robot_arm_driver->is_connected()) {
            tr.wrench_6d = impl_->arm_state_scratch.external_wrench_6d;
        }
        tr.registration_residual_um = live_reg_residual_um;
        tr.min_sdf_um = out_min_sdf_um;
        tr.actuation_gate = arm_safety_gate;
        tr.workspace_clamped = was_clamped;

        auto& st = impl_->telem_status_scratch;
        st.timestamp_ns = now_ns;
        st.frame_seq = static_cast<uint64_t>(impl_->loop_seq);
        st.interlock_cause = ilock.active_fault;
        st.interlock_cleared = ilock.is_cleared;
        st.has_stale_sensor = snap.has_stale_critical_sensor;
        st.stale_slot_mask = snap.stale_slot_mask;
        st.min_tracking_confidence = snap.min_tracking_confidence;
        if (ilock.is_cleared && !snap.has_stale_critical_sensor) {
            std::snprintf(st.status_message.data(), st.status_message.size(), "NOMINAL");
        } else {
            std::snprintf(st.status_message.data(), st.status_message.size(),
                          "%s", interlock_cause_label(ilock.active_fault));
        }

        const bool has_slice = HAL::ITelemetrySink::extract_central_slice_from_snapshot(
            snap, impl_->telem_image_scratch);

        for (auto& sink : impl_->telemetry_sinks) {
            if (!sink || !sink->is_running()) {
                continue;
            }
            (void)sink->publish_transform(tr);
            (void)sink->publish_status(st);
            if (has_slice) {
                (void)sink->publish_image_slice(impl_->telem_image_scratch);
            }
        }
    }

    return pushed && ilock.is_cleared;
}

SteadyStateBenchmarkMetrics ProcedureProfileRunner::run_steady_state_benchmark(uint32_t frame_count) {
    SteadyStateBenchmarkMetrics metrics{};
    if (!is_armed_ || frame_count == 0U || !rearm_bar0_nominal()) {
        return metrics;
    }

    const auto& primary_phy = profile_.actuator_phys.front();
    metrics.active_sensor_slots = static_cast<uint32_t>(profile_.sensor_slots.size());
    metrics.primary_phy_id = primary_phy.phy_id;
    metrics.pacer_hz = primary_phy.pacer_hz;
    metrics.real_onnx_weights_executed =
        (impl_->trt_engine && impl_->trt_engine->is_hardware_accelerated()) ||
        (impl_->onnx_engine->is_model_loaded() && impl_->onnx_engine->is_hardware_accelerated());

    // 2 Warm-up closed-loop frames to prime ONNX Runtime execution arenas
    for (uint32_t w = 0; w < 2U; ++w) {
        double warm_loop = 0.0;
        double warm_onnx = 0.0;
        int32_t warm_sdf = 0;
        if (!execute_single_closed_loop_tick(warm_loop, warm_onnx, warm_sdf)) {
            return metrics;
        }
    }

    const uint32_t dispatched_before = impl_->fpga_bus->get_phy_frames_dispatched(primary_phy.phy_id);
    std::vector<double> loop_latencies_ms;
    loop_latencies_ms.reserve(frame_count);
    double onnx_sum_ms = 0.0;
    double pacer_sync_sum_ms = 0.0;
    int32_t min_sdf_observed = 1'000'000;

    for (uint32_t i = 0; i < frame_count; ++i) {
        double loop_ms = 0.0;
        double onnx_ms = 0.0;
        int32_t sdf_um = 0;
        if (!execute_single_closed_loop_tick(loop_ms, onnx_ms, sdf_um)) {
            return metrics;
        }
        loop_latencies_ms.push_back(loop_ms);
        onnx_sum_ms += onnx_ms;
        pacer_sync_sum_ms += impl_->last_pacer_sync_ms;
        min_sdf_observed = std::min(min_sdf_observed, sdf_um);
    }

    std::sort(loop_latencies_ms.begin(), loop_latencies_ms.end());
    const double sum_ms = std::accumulate(loop_latencies_ms.begin(), loop_latencies_ms.end(), 0.0);
    const size_t p99_idx = std::min<size_t>(
        loop_latencies_ms.size() - 1U,
        static_cast<size_t>(std::ceil(0.99 * static_cast<double>(loop_latencies_ms.size()))) - 1U);

    metrics.frames_executed = frame_count;
    metrics.mean_loop_latency_ms = sum_ms / static_cast<double>(frame_count);
    metrics.p99_loop_latency_ms = loop_latencies_ms[p99_idx];
    metrics.min_loop_latency_ms = loop_latencies_ms.front();
    metrics.max_loop_latency_ms = loop_latencies_ms.back();
    metrics.mean_onnx_inference_ms = onnx_sum_ms / static_cast<double>(frame_count);
    metrics.mean_hw_pacer_sync_ms = pacer_sync_sum_ms / static_cast<double>(frame_count);
    metrics.steady_state_min_sdf_um = min_sdf_observed;
    metrics.phy_frames_dispatched =
        impl_->fpga_bus->get_phy_frames_dispatched(primary_phy.phy_id) - dispatched_before;
    metrics.blackbox_frames_recorded = impl_->blackbox.total_frames_recorded();
    metrics.passed =
        (metrics.phy_frames_dispatched == frame_count) &&
        (metrics.mean_loop_latency_ms < 12.0) &&
        (metrics.steady_state_min_sdf_um >= static_cast<int32_t>(profile_.fpga_bar0_safety.min_sdf_floor_um)) &&
        impl_->fpga_bus->get_interlock_status().is_cleared;

    return metrics;
}

HazardVerificationResult ProcedureProfileRunner::run_hazard_scenario(HazardScenario scenario) {
    HazardVerificationResult res{};
    res.profile_id = profile_.profile_id;
    res.scenario = scenario;
    res.scenario_name = hazard_scenario_label(scenario);

    if (!is_armed_ || !rearm_bar0_nominal()) {
        return res;
    }

    auto& fpga = *impl_->fpga_bus;
    const auto& primary_phy = profile_.actuator_phys.front();

    // Prime 2 nominal active closed-loop frames into the 524B ring buffer immediately prior to fault
    for (uint32_t k = 0; k < 2U; ++k) {
        double l_ms = 0.0;
        double o_ms = 0.0;
        int32_t s_um = 0;
        if (!execute_single_closed_loop_tick(l_ms, o_ms, s_um)) {
            return res;
        }
    }

    const HAL::ActuatorSetpoint active_sp = build_nominal_setpoint(impl_->loop_seq++, true);

    switch (scenario) {
        case HazardScenario::SUPRATHRESHOLD_MOTION_OR_FORCE: {
            res.iso14971_hazard_id = "ISO-14971-HAZ-" + profile_.badge + "-01-MOTION-FORCE";
            res.expected_cause = HAL::InterlockCause::MOTION_WATCHDOG;

            const float limit_f = static_cast<float>(profile_.fpga_bar0_safety.max_motion_um);
            for (auto& twin : impl_->sensor_twins) {
                if (!twin->is_volumetric()) {
                    twin->inject_motion_spike_um(limit_f * 1.35f, limit_f * 0.65f, 20.0f);
                    if (impl_->max_allowed_force_n > 0.0f &&
                        twin->modality() == HAL::SensorModality::FORCE_BIO_TELEMETRY) {
                        twin->inject_force_spike_n(impl_->max_allowed_force_n * 1.85f);
                    }
                }
            }
            double l_ms = 0.0;
            double o_ms = 0.0;
            int32_t s_um = 0;
            (void)execute_single_closed_loop_tick(l_ms, o_ms, s_um);
            break;
        }

        case HazardScenario::ANATOMICAL_SDF_FLOOR_BREACH: {
            res.iso14971_hazard_id = "ISO-14971-HAZ-" + profile_.badge + "-02-SDF-FLOOR";
            res.expected_cause = HAL::InterlockCause::SDF_FLOOR_BREACH;

            // Run sensor + ONNX tick, then inject encroached signed-distance margin below min_sdf_floor_um
            (void)impl_->sensor_ring.poll_and_fuse_tick();
            const int32_t breached_sdf_um =
                static_cast<int32_t>(profile_.fpga_bar0_safety.min_sdf_floor_um) / 4 - 20;
            fpga.write_reg32(HAL::FPGARegisters::REG_MIN_SDF_UM, static_cast<uint32_t>(breached_sdf_um));
            break;
        }

        case HazardScenario::SENSOR_CONFIDENCE_DROPOUT: {
            res.iso14971_hazard_id = "ISO-14971-HAZ-" + profile_.badge + "-03-CONF-DROPOUT";
            res.expected_cause = HAL::InterlockCause::OPTICAL_FIBER_BREAK;

            for (auto& twin : impl_->sensor_twins) {
                twin->inject_confidence_dropout(0.15f);
            }
            double l_ms = 0.0;
            double o_ms = 0.0;
            int32_t s_um = 0;
            (void)execute_single_closed_loop_tick(l_ms, o_ms, s_um);
            break;
        }

        case HazardScenario::BAR0_FRAME_PARITY_CORRUPTION: {
            res.iso14971_hazard_id = "ISO-14971-HAZ-" + profile_.badge + "-04-BAR0-PARITY";
            res.expected_cause = HAL::InterlockCause::FRAME_PARITY_ERROR;

            HAL::PackedActuatorFrame corrupted = impl_->actuator_driver->pack_setpoint(active_sp);
            corrupted.raw ^= (1ULL << 21); // Single-bit corruption -> odd parity across 64-bit word
            fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_PUSH_LO, corrupted.lo());
            fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_PUSH_HI, corrupted.hi());
            break;
        }

        case HazardScenario::MODALITY_SPECIFIC_HARDWARE_GATE: {
            if (primary_phy.phy_id == 0U) {
                // P1 (oct_laser_microablation): Host Watchdog Heartbeat Freeze -> WATCHDOG_TIMEOUT
                res.iso14971_hazard_id = "ISO-14971-HAZ-OCT-LSR-05-WATCHDOG-TIMEOUT";
                res.expected_cause = HAL::InterlockCause::WATCHDOG_TIMEOUT;

                const uint32_t hw_timeout_ms =
                    std::max<uint32_t>(1U, profile_.fpga_bar0_safety.watchdog_timeout_ms);
                fpga.set_watchdog_timeout_ms(hw_timeout_ms);

                // The host pre-buffers a safe slew trajectory (actuation gate closed) covering the
                // watchdog window + 6 ms margin into the 1024-deep hardware FIFO, then freezes its
                // heartbeat: the 20 kHz stream keeps flowing, so only the SAF-01 heartbeat watchdog
                // (not the real-time FIFO underrun check) may latch.
                const uint32_t window_ms = std::max<uint32_t>(hw_timeout_ms, 10U) + 6U;
                const uint32_t prebuffer_frames = std::clamp<uint32_t>(
                    static_cast<uint32_t>((static_cast<uint64_t>(window_ms) * primary_phy.pacer_hz) / 1000ULL),
                    1U, 1000U);
                for (uint32_t f = 0; f < prebuffer_frames; ++f) {
                    const HAL::PackedActuatorFrame slew =
                        impl_->actuator_driver->pack_setpoint(build_nominal_setpoint(impl_->loop_seq++, false));
                    fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_PUSH_LO, slew.lo());
                    fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_PUSH_HI, slew.hi());
                }
                fpga.feed_watchdog(monotonic_now_ns());

                for (uint32_t wait_ms = 0; wait_ms < hw_timeout_ms + 45U; ++wait_ms) {
                    if (!fpga.get_interlock_status().is_cleared) {
                        break;
                    }
                    // 1 ms of hardware time (wall clock on VirtualFPGABus, 100k RTL cycles on Verilator)
                    fpga.advance_hardware_time_ns(1'000'000ULL);
                }
                fpga.set_watchdog_timeout_ms(250U);
            } else if (primary_phy.phy_id == 1U) {
                // P2 (ultrasound_hifu_ablation): Physical 24V E-Stop Loop Open -> E_STOP_BUTTON
                res.iso14971_hazard_id = "ISO-14971-HAZ-US-HIFU-05-ESTOP-OPEN";
                res.expected_cause = HAL::InterlockCause::E_STOP_BUTTON;

                // Physically open the 24V E-Stop loop (RTL pin / virtual BAR0 mirror)
                fpga.set_estop_loop_closed(false);
                fpga.trip_interlock(HAL::InterlockCause::E_STOP_BUTTON);
                // Confirm hardware prevents reset while E-Stop loop remains physically open
                if (fpga.reset_interlock()) {
                    return res;
                }
            } else if (primary_phy.phy_id == 2U) {
                // P3 (fluorescence_robot_resection): Dead-Man Foot-Pedal Release -> FOOT_PEDAL_RELEASE
                res.iso14971_hazard_id = "ISO-14971-HAZ-FL-ROBO-05-FOOT-PEDAL";
                res.expected_cause = HAL::InterlockCause::FOOT_PEDAL_RELEASE;

                fpga.set_foot_pedal_pressed(false);
                fpga.trip_interlock(HAL::InterlockCause::FOOT_PEDAL_RELEASE);
            } else {
                // P4 (ivus_ecg_pulsed_field): Out-of-Window Cardiac ECG R-Wave HV Pulse -> ECG_WINDOW_VETO
                res.iso14971_hazard_id = "ISO-14971-HAZ-IRE-PFA-05-ECG-VETO";
                res.expected_cause = HAL::InterlockCause::ECG_WINDOW_VETO;

                for (auto& twin : impl_->sensor_twins) {
                    twin->inject_ecg_window_state(false);
                }
                (void)impl_->sensor_ring.poll_and_fuse_tick();
                const auto snap = impl_->sensor_ring.get_fused_snapshot();
                fpga.set_ecg_rwave_window_ok(snap.ecg_rwave_in_window);
                (void)impl_->actuator_driver->push_to_fpga(fpga, active_sp);
                fpga.await_actuator_dispatch();
            }
            break;
        }
    }

    // Let the hardware pacer consume anything still queued (immediate on VirtualFPGABus)
    fpga.await_actuator_dispatch();

    // Verify immediate hardware latch, <= 2 clock cutoff, and 0 post-trip actuation pulses
    const auto status_after_fault = fpga.get_interlock_status();
    res.latched_cause = status_after_fault.active_fault;
    res.fault_clk_delta = fpga.read_reg32(HAL::FPGARegisters::REG_FAULT_CLK_DELTA);

    const uint32_t dispatched_at_trip = fpga.get_phy_frames_dispatched(primary_phy.phy_id);
    const bool post_push_accepted = impl_->actuator_driver->push_to_fpga(fpga, active_sp);
    const HAL::PackedActuatorFrame raw_retry = impl_->actuator_driver->pack_setpoint(active_sp);
    fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_PUSH_LO, raw_retry.lo());
    fpga.write_reg32(HAL::FPGARegisters::REG_FIFO_PUSH_HI, raw_retry.hi());
    // Give the pacer two full frame periods to (not) launch anything post-trip
    fpga.advance_hardware_time_ns(2ULL * pacer_frame_period_ns());
    const uint32_t dispatched_after_retry = fpga.get_phy_frames_dispatched(primary_phy.phy_id);
    res.post_trip_pulses = dispatched_after_retry - dispatched_at_trip;

    // Sample post-fault Zero-PHI frame & freeze immutable hash-chained ledger entry
    impl_->rtl_clk_tick += 1ULL;
    impl_->blackbox.record_from_fpga(
        fpga,
        monotonic_now_ns(),
        impl_->rtl_clk_tick,
        0,
        0,
        0U,
        primary_phy.phy_id,
        0U,
        2U);

    const auto frozen_entry = impl_->blackbox.freeze_fault_window(res.iso14971_hazard_id);
    res.ledger_entry_sha256 = frozen_entry.chain_hash_sha256;
    res.ledger_ecdsa_sig_hex = frozen_entry.ecdsa_p256_sig_hex;
    res.ledger_integrity_verified = impl_->blackbox.verify_ledger_integrity();
    res.ecdsa_sig_verified = Safety::BlackBox524BRecorder::verify_ecdsa_p256_hex(
        frozen_entry.chain_hash_sha256,
        frozen_entry.ecdsa_p256_sig_hex,
        impl_->blackbox.device_public_key_pem());

    const std::string cert_json = impl_->blackbox.synthesize_vv_certificate_json();
    const std::string cert_sha = extract_json_hex_field(cert_json, "certificate_body_sha256");
    const std::string cert_sig = extract_json_hex_field(cert_json, "certificate_ecdsa_p256_sig_hex");
    res.vv_certificate_verified =
        !cert_sha.empty() &&
        !cert_sig.empty() &&
        (cert_json.find("\"ledger_integrity_verified\":true") != std::string::npos) &&
        (cert_json.find("\"contains_phi\":false") != std::string::npos) &&
        Safety::BlackBox524BRecorder::verify_ecdsa_p256_hex(
            cert_sha, cert_sig, impl_->blackbox.device_public_key_pem());

    // Restore E-Stop / fault states so subsequent scenarios can rearm cleanly
    restore_physical_safety_loop();
    for (auto& twin : impl_->sensor_twins) {
        twin->clear_fault_injections();
    }
    impl_->registration_engine.reset_motion_interlock();
    impl_->injected_registration_residual_um = 0.0f;
    impl_->has_prev_actuator_target = false;
    impl_->last_kinematics.registration_veto_triggered = false;

    res.passed =
        !status_after_fault.is_cleared &&
        !post_push_accepted &&
        (res.latched_cause == res.expected_cause) &&
        (res.fault_clk_delta >= 1U && res.fault_clk_delta <= 2U) &&
        (res.post_trip_pulses == 0U) &&
        (res.ledger_entry_sha256.size() == 64U) &&
        res.ledger_integrity_verified &&
        res.ecdsa_sig_verified &&
        res.vv_certificate_verified;

    return res;
}

const Safety::BlackBox524BRecorder& ProcedureProfileRunner::blackbox_recorder() const noexcept {
    return impl_->blackbox;
}

std::string ProcedureProfileRunner::export_vv_certificate_json() const {
    return impl_->blackbox.synthesize_vv_certificate_json();
}

bool ProcedureProfileRunner::replace_sensor_slot_driver(
    uint8_t slot_id,
    std::shared_ptr<HAL::ISensorDriver> driver)
{
    if (!driver) {
        return false;
    }
    (void)impl_->sensor_ring.unregister_sensor(slot_id);
    if (!impl_->sensor_ring.register_sensor(slot_id, driver)) {
        return false;
    }
    if (!driver->is_running()) {
        return driver->start();
    }
    return true;
}

bool ProcedureProfileRunner::attach_robot_arm_driver(
    std::shared_ptr<Robotics::IRobotArmDriver> arm_driver)
{
    if (!arm_driver) {
        return false;
    }
    if (!arm_driver->is_connected() && !arm_driver->connect()) {
        return false;
    }
    (void)arm_driver->enable_servo();
    impl_->robot_arm_driver = std::move(arm_driver);
    impl_->robot_arm_attached = true;
    return true;
}

std::shared_ptr<Robotics::IRobotArmDriver> ProcedureProfileRunner::robot_arm_driver() const noexcept {
    return impl_->robot_arm_driver;
}

bool ProcedureProfileRunner::add_telemetry_sink(std::shared_ptr<HAL::ITelemetrySink> sink) {
    if (!sink) {
        return false;
    }
    if (!sink->is_running() && !sink->start()) {
        return false;
    }
    impl_->telemetry_sinks.push_back(std::move(sink));
    return true;
}

void ProcedureProfileRunner::clear_telemetry_sinks() {
    impl_->telemetry_sinks.clear();
}

void ProcedureProfileRunner::set_safety_floor_um(uint32_t safety_floor_um) noexcept {
    if (safety_floor_um > 0U) {
        profile_.fpga_bar0_safety.min_sdf_floor_um = safety_floor_um;
        if (is_armed_ && impl_->fpga_bus) {
            impl_->fpga_bus->write_reg32(HAL::FPGARegisters::REG_SAFETY_FLOOR_UM, safety_floor_um);
        }
    }
}

void ProcedureProfileRunner::set_world_to_actuator_transform(
    const std::array<float, 16>& T_world_to_actuator_row_major) noexcept
{
    Registration::Matrix4x4f M{};
    M.m = T_world_to_actuator_row_major;
    impl_->custom_world_to_actuator = M;
    impl_->has_custom_world_to_actuator = true;
    impl_->registration_engine.set_world_to_actuator_transform(M);
}

std::array<float, 16> ProcedureProfileRunner::get_world_to_actuator_transform() const noexcept {
    return impl_->registration_engine.get_world_to_actuator_transform().m;
}

void ProcedureProfileRunner::set_max_registration_error_um(float max_error_um) noexcept {
    impl_->max_registration_error_um = std::max(0.0f, max_error_um);
    impl_->has_custom_max_reg_error = true;
}

void ProcedureProfileRunner::inject_registration_residual_um(float residual_um) noexcept {
    impl_->injected_registration_residual_um = std::max(0.0f, residual_um);
}

bool ProcedureProfileRunner::step_closed_loop_tick(
    double* out_loop_ms,
    double* out_onnx_ms,
    int32_t* out_min_sdf_um)
{
    if (!is_armed_) {
        return false;
    }
    double l_ms = 0.0;
    double o_ms = 0.0;
    int32_t sdf_um = 0;
    const bool ok = execute_single_closed_loop_tick(l_ms, o_ms, sdf_um);
    if (out_loop_ms) *out_loop_ms = l_ms;
    if (out_onnx_ms) *out_onnx_ms = o_ms;
    if (out_min_sdf_um) *out_min_sdf_um = sdf_um;
    return ok;
}

ClosedLoopKinematicsTelemetry ProcedureProfileRunner::last_kinematics_telemetry() const noexcept {
    return impl_->last_kinematics;
}

HAL::ActuatorSetpoint ProcedureProfileRunner::compute_se3_closed_loop_setpoint(
    const std::array<float, 3>& target_actuator_mm,
    bool gate_open,
    bool has_positive_margin,
    bool ecg_window_ok,
    std::array<float, 3>& out_clamped_mm,
    bool& out_was_clamped) noexcept
{
    const auto& phy = profile_.actuator_phys.front();
    HAL::ActuatorSetpoint sp{};
    out_was_clamped = false;

    const float raw_x = target_actuator_mm[0];
    const float raw_y = target_actuator_mm[1];
    const float raw_z = target_actuator_mm[2];

    switch (static_cast<HAL::ActuatorPhyId>(phy.phy_id)) {
        case HAL::ActuatorPhyId::XY2_100: {
            float half_field_mm = 10.0f;
            if (impl_->f_theta_compensator) {
                half_field_mm = impl_->f_theta_compensator->get_parameters().field_size_mm * 0.5f;
            }
            const float cx = std::clamp(raw_x, -half_field_mm, half_field_mm);
            const float cy = std::clamp(raw_y, -half_field_mm, half_field_mm);
            const float cz = std::clamp(raw_z, -5.0f, 5.0f);
            out_was_clamped = (cx != raw_x) || (cy != raw_y) || (cz != raw_z);
            out_clamped_mm = {cx, cy, cz};

            int16_t gx_counts = 0;
            int16_t gy_counts = 0;
            const Ablation::Point3D target_pt{cx, cy, cz};

            if (impl_->trajectory_planner) {
                impl_->trajectory_waypoints_mm.clear();
                if (impl_->has_prev_actuator_target) {
                    impl_->trajectory_waypoints_mm.push_back(impl_->prev_commanded_actuator_mm);
                }
                impl_->trajectory_waypoints_mm.push_back(target_pt);

                Ablation::LaserParams laser{};
                laser.pulse_energy_uj = 12.5f;
                laser.repetition_rate_khz = 200.0f;
                if (impl_->trajectory_planner->plan_trajectory(
                        impl_->trajectory_waypoints_mm, laser, impl_->planned_trajectory) &&
                    !impl_->planned_trajectory.empty()) {
                    gx_counts = impl_->planned_trajectory.back().galvo_x_counts;
                    gy_counts = impl_->planned_trajectory.back().galvo_y_counts;
                } else if (impl_->f_theta_compensator) {
                    (void)impl_->f_theta_compensator->forward_compensate(cx, cy, gx_counts, gy_counts);
                }
            } else if (impl_->f_theta_compensator) {
                (void)impl_->f_theta_compensator->forward_compensate(cx, cy, gx_counts, gy_counts);
            }

            impl_->prev_commanded_actuator_mm = target_pt;
            impl_->has_prev_actuator_target = true;

            sp.ch_a = gx_counts;
            sp.ch_b = gy_counts;
            sp.ch_c = 13U;
            sp.actuation_gate = gate_open;
            sp.is_positive_margin = has_positive_margin;
            sp.phy_submode = 0x1U;
            break;
        }

        case HAL::ActuatorPhyId::HIFU_SPI: {
            const float cx = std::clamp(raw_x, -50.0f, 50.0f);
            const float cy = std::clamp(raw_y, -50.0f, 50.0f);
            const float cz = std::clamp(raw_z, 0.0f, 120.0f);
            out_was_clamped = (cx != raw_x) || (cy != raw_y) || (cz != raw_z);
            out_clamped_mm = {cx, cy, cz};
            sp = HAL::HifuSpiActuatorDriver::make_focal_setpoint(cx, cy, 85.0f, gate_open);
            sp.is_positive_margin = has_positive_margin;
            break;
        }

        case HAL::ActuatorPhyId::ROBOT_CANFD: {
            const float cx = std::clamp(raw_x, -25.0f, 25.0f);
            const float cy = std::clamp(raw_y, -25.0f, 25.0f);
            const float cz = std::clamp(raw_z, -25.0f, 25.0f);
            out_was_clamped = (cx != raw_x) || (cy != raw_y) || (cz != raw_z);
            out_clamped_mm = {cx, cy, cz};
            // Proportional Cartesian position-delta velocity servoing (mm -> mm/s)
            const float vx = std::clamp(cx * 4.0f, -25.0f, 25.0f);
            const float vy = std::clamp(cy * 4.0f, -25.0f, 25.0f);
            const float vz = std::clamp(cz * 1.0f, -10.0f, 10.0f);
            sp = HAL::RobotCanFdActuatorDriver::make_velocity_setpoint(vx, vy, vz, gate_open);
            sp.is_positive_margin = has_positive_margin;
            break;
        }

        case HAL::ActuatorPhyId::PIEZO_DAC: {
            const float cx = std::clamp(raw_x, -0.100f, 0.100f);
            const float cy = std::clamp(raw_y, -0.100f, 0.100f);
            const float cz = std::clamp(raw_z, -0.025f, 0.025f);
            out_was_clamped = (cx != raw_x) || (cy != raw_y) || (cz != raw_z);
            out_clamped_mm = {cx, cy, cz};
            sp = HAL::PiezoDacActuatorDriver::make_stage_setpoint(
                100.0f + cx * 1000.0f,
                100.0f + cy * 1000.0f,
                25.0f + cz * 1000.0f,
                gate_open);
            sp.is_positive_margin = has_positive_margin;
            break;
        }

        case HAL::ActuatorPhyId::IRE_HV: {
            const float cx = std::clamp(raw_x, -15.0f, 15.0f);
            const float cy = std::clamp(raw_y, -15.0f, 15.0f);
            const float cz = std::clamp(raw_z, -15.0f, 15.0f);
            out_was_clamped = (cx != raw_x) || (cy != raw_y) || (cz != raw_z);
            out_clamped_mm = {cx, cy, cz};

            uint16_t pair_mask = 0x000FU;
            if (std::abs(cx) > 0.25f || std::abs(cy) > 0.25f) {
                pair_mask = 0U;
                pair_mask |= (cx >= 0.0f) ? 0x0003U : 0x000CU;
                pair_mask |= (cy >= 0.0f) ? 0x0030U : 0x00C0U;
            }
            const bool ire_gate = gate_open && (!profile_.fpga_bar0_safety.require_ecg_rwave_sync || ecg_window_ok);
            sp = HAL::IreHvActuatorDriver::make_pulse_setpoint(pair_mask, 20U, 2400U, ire_gate);
            sp.is_positive_margin = has_positive_margin;
            break;
        }

        default: {
            out_clamped_mm = target_actuator_mm;
            sp.actuation_gate = gate_open;
            sp.is_positive_margin = has_positive_margin;
            sp.ch_c = 1000U;
            break;
        }
    }

    if (sp.ch_c > phy.max_ch_c_counts) {
        sp.ch_c = phy.max_ch_c_counts;
    }
    return sp;
}

} // namespace SurgicalCore::Benchmark
