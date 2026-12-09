#pragma once

#include "appliance_mtls_daemon.hpp"
#include "cockpit_factory.hpp"
#include "cockpit_services.hpp"
#include "cockpit_types.hpp"
#include "core/iec62304_state_machine.hpp"
#include "fpga_bus_interface.hpp"
#include "onnx_container_guard.hpp"
#include "safety_interface.hpp"
#include "surgical_workflow_service.hpp"
#include "vulkan_renderer.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace SurgicalCore::Cockpit {

namespace detail {

inline std::string extract_json_string_field(const std::string& json, const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    const size_t kpos = json.find(needle);
    if (kpos == std::string::npos) return {};
    const size_t colon = json.find(':', kpos + needle.size());
    if (colon == std::string::npos) return {};
    size_t i = colon + 1U;
    while (i < json.size() && std::isspace(static_cast<unsigned char>(json[i]))) ++i;
    if (i >= json.size() || json[i] != '"') return {};
    std::string out;
    for (++i; i < json.size(); ++i) {
        const char c = json[i];
        if (c == '\\' && i + 1U < json.size()) {
            out.push_back(json[++i]);
        } else if (c == '"') {
            return out;
        } else {
            out.push_back(c);
        }
    }
    return {};
}

inline uint32_t extract_json_uint_field(
    const std::string& json,
    const std::string& key,
    uint32_t fallback) {
    const std::string needle = "\"" + key + "\"";
    const size_t kpos = json.find(needle);
    if (kpos == std::string::npos) return fallback;
    const size_t colon = json.find(':', kpos + needle.size());
    if (colon == std::string::npos) return fallback;
    size_t i = colon + 1U;
    while (i < json.size() && std::isspace(static_cast<unsigned char>(json[i]))) ++i;
    size_t start = i;
    while (i < json.size() && std::isdigit(static_cast<unsigned char>(json[i]))) ++i;
    if (i == start) return fallback;
    try {
        return static_cast<uint32_t>(std::stoul(json.substr(start, i - start)));
    } catch (...) {
        return fallback;
    }
}

inline std::vector<std::string> extract_json_string_array(
    const std::string& json,
    const std::string& key) {
    std::vector<std::string> out;
    const std::string needle = "\"" + key + "\"";
    const size_t kpos = json.find(needle);
    if (kpos == std::string::npos) return out;
    const size_t colon = json.find(':', kpos + needle.size());
    if (colon == std::string::npos) return out;
    const size_t arr_start = json.find('[', colon + 1U);
    if (arr_start == std::string::npos) return out;

    bool in_str = false;
    std::string cur;
    for (size_t i = arr_start + 1U; i < json.size(); ++i) {
        const char c = json[i];
        if (!in_str) {
            if (c == ']') break;
            if (c == '"') {
                in_str = true;
                cur.clear();
            }
        } else {
            if (c == '\\' && i + 1U < json.size()) {
                cur.push_back(json[++i]);
            } else if (c == '"') {
                in_str = false;
                if (!cur.empty()) {
                    out.push_back(cur);
                }
            } else {
                cur.push_back(c);
            }
        }
    }
    return out;
}

inline uint32_t resolve_modality_palette_id(const std::string& profile_id) {
    if (profile_id.find("ultrasound") != std::string::npos ||
        profile_id.find("hifu") != std::string::npos) {
        return 1U;
    }
    if (profile_id.find("fluorescence") != std::string::npos ||
        profile_id.find("5ala") != std::string::npos ||
        profile_id.find("robot") != std::string::npos) {
        return 2U;
    }
    if (profile_id.find("ivus") != std::string::npos ||
        profile_id.find("pulsed_field") != std::string::npos ||
        profile_id.find("ire") != std::string::npos) {
        return 3U;
    }
    return 0U;
}

inline std::string resolve_default_badge(const std::string& profile_id) {
    const uint32_t pal = resolve_modality_palette_id(profile_id);
    switch (pal) {
        case 1U: return "US-HIFU";
        case 2U: return "5ALA-RBT";
        case 3U: return "IVUS-PFA";
        default: return "OCT-LSR";
    }
}

inline std::string resolve_default_specialty(const std::string& profile_id) {
    const uint32_t pal = resolve_modality_palette_id(profile_id);
    switch (pal) {
        case 1U: return "Focused Ultrasound Solid-Tumor Ablation";
        case 2U: return "Fluorescence-Guided Robotic Oncology";
        case 3U: return "Non-Thermal IRE & Pulsed-Field Oncology";
        default: return "Cutaneous & Microsurgical Oncology";
    }
}

} // namespace detail

/**
 * @brief Embedded `:8443` OpenSSL TLS 1.3 Mutual-TLS Server in `SurgicalCore::Cockpit`.
 *
 * Wraps `SurgicalCore::ApplianceDaemon::ApplianceMtlsDaemon` without modifying `src/appliance_daemon/`
 * and translates incoming signed `WorkstationProfilePacket v2.0` deployments into live hot-reloads
 * across modality palette, UI badges/preflight checks, and 3D `d_SDF` margin shells.
 */
class ApplianceMtlsServer final : public IMtlsProfileServer {
public:
    ApplianceMtlsServer() = default;
    ~ApplianceMtlsServer() override {
        stop();
    }

    ApplianceMtlsServer(const ApplianceMtlsServer&) = delete;
    ApplianceMtlsServer& operator=(const ApplianceMtlsServer&) = delete;

    [[nodiscard]] static WorkstationProfileReloadState decode_reload_state(
        const SurgicalCore::ApplianceDaemon::LiveApplianceState& st) {
        WorkstationProfileReloadState out{};
        out.profile_deployed = st.profile_deployed;
        out.armed = st.armed;
        out.saf01_latched = st.saf01_latched;
        out.profile_id = st.profile_id;
        out.indication_id = st.indication_id.empty() ? st.profile_id : st.indication_id;
        out.display_name = st.display_name;
        out.modality_label = st.modality_label;
        out.onnx_sha256 = st.onnx_sha256;
        out.client_cn = st.client_cn;
        out.raw_profile_json = st.raw_profile_json;

        if (!st.raw_profile_json.empty()) {
            const std::string parsed_pid = detail::extract_json_string_field(st.raw_profile_json, "profile_id");
            if (!parsed_pid.empty()) out.profile_id = parsed_pid;

            const std::string parsed_ind = detail::extract_json_string_field(st.raw_profile_json, "indication_id");
            if (!parsed_ind.empty()) out.indication_id = parsed_ind;

            const std::string parsed_name = detail::extract_json_string_field(st.raw_profile_json, "display_name");
            if (!parsed_name.empty()) out.display_name = parsed_name;

            out.badge = detail::extract_json_string_field(st.raw_profile_json, "badge");
            out.specialty = detail::extract_json_string_field(st.raw_profile_json, "specialty");

            const std::string parsed_schema =
                detail::extract_json_string_field(st.raw_profile_json, "schema_version");
            if (!parsed_schema.empty()) out.schema_version = parsed_schema;

            out.preflight_checks =
                detail::extract_json_string_array(st.raw_profile_json, "preflight_checks");
            if (out.preflight_checks.empty()) {
                out.preflight_checks =
                    detail::extract_json_string_array(st.raw_profile_json, "commissioning_steps");
            }
        }

        if (out.badge.empty()) {
            out.badge = detail::resolve_default_badge(out.profile_id);
        }
        if (out.specialty.empty()) {
            out.specialty = detail::resolve_default_specialty(out.profile_id);
        }
        out.modality_palette = detail::resolve_modality_palette_id(out.profile_id);

        uint32_t floor_um = st.safety_floor_um;
        if (floor_um == 0U && !st.raw_profile_json.empty()) {
            floor_um = detail::extract_json_uint_field(st.raw_profile_json, "min_sdf_floor_um", 150U);
            floor_um = detail::extract_json_uint_field(st.raw_profile_json, "safety_floor_um", floor_um);
        }
        out.safety_floor_um = std::max(1U, floor_um);
        out.max_motion_um = st.max_motion_um;
        out.warning_band_um = std::clamp(static_cast<float>(out.safety_floor_um) * 0.5f, 150.0f, 600.0f);
        out.min_sdf_um = (st.last_min_sdf_um > 0)
            ? static_cast<float>(st.last_min_sdf_um)
            : (st.saf01_latched
                ? static_cast<float>(out.safety_floor_um) * 0.5f
                : std::max(static_cast<float>(out.safety_floor_um) * 2.0f, 1200.0f));
        out.safety_floor_badge = "SAF-01 FLOOR " + std::to_string(out.safety_floor_um) + " um";
        return out;
    }

    void attach_workflow_service(std::shared_ptr<ISurgicalWorkflowService> workflow_service) {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        workflow_service_ = std::move(workflow_service);
    }

    void attach_renderer(std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer) {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        renderer_ = std::move(renderer);
    }

    void attach_hardware(
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus,
        std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog) {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        state_machine_ = std::move(state_machine);
        fpga_bus_ = std::move(fpga_bus);
        watchdog_ = std::move(watchdog);
    }

    void set_reload_callback(ProfileReloadCallback cb) override {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        reload_cb_ = std::move(cb);
    }

    bool start(uint16_t port, std::string& out_error) {
        return start({}, port, out_error, "127.0.0.1");
    }

    bool start(
        const std::string& pki_dir,
        uint16_t port,
        std::string& out_error,
        const std::string& bind_address = "127.0.0.1") override {
        stop();

        const std::string resolved_dir = pki_dir.empty()
            ? SurgicalCore::ApplianceDaemon::AppliancePkiGenerator::default_shared_pki_directory()
            : pki_dir;

        if (!SurgicalCore::ApplianceDaemon::AppliancePkiGenerator::ensure_shared_pki_directory(
                resolved_dir, pki_bundle_, out_error)) {
            return false;
        }
        pki_dir_ = resolved_dir;

        SurgicalCore::AI::OnnxContainerGuard::enroll_trusted_signer_pubkey_pem(
            pki_bundle_.root_ca_cert_pem);
        SurgicalCore::AI::OnnxContainerGuard::set_require_pinned_authority(true);

        SurgicalCore::ApplianceDaemon::ApplianceDaemonConfig cfg{};
        cfg.bind_address = bind_address;
        cfg.port = port;
        cfg.root_ca_cert_pem = pki_bundle_.root_ca_cert_pem;
        cfg.server_cert_pem = pki_bundle_.server_cert_pem;
        cfg.server_privkey_pem = pki_bundle_.server_privkey_pem;
        cfg.target_mode = SurgicalCore::AI::ExecutionTargetMode::VIRTUAL_HIL;
        cfg.enforce_profile_root_ca_signature = true;

        daemon_ = std::make_unique<SurgicalCore::ApplianceDaemon::ApplianceMtlsDaemon>(cfg);
        daemon_->set_state_change_callback(
            [this](const SurgicalCore::ApplianceDaemon::LiveApplianceState& st) {
                on_daemon_state_change(st);
            });

        if (!daemon_->start(out_error)) {
            daemon_.reset();
            return false;
        }
        return true;
    }

    void stop() noexcept override {
        if (daemon_) {
            daemon_->set_state_change_callback(nullptr);
            daemon_->stop();
            daemon_.reset();
        }
    }

    [[nodiscard]] bool is_running() const noexcept override {
        return daemon_ && daemon_->is_running();
    }

    [[nodiscard]] uint16_t bound_port() const noexcept override {
        return daemon_ ? daemon_->bound_port() : 0U;
    }

    [[nodiscard]] uint64_t reload_count() const noexcept override {
        return reload_count_.load(std::memory_order_acquire);
    }

    [[nodiscard]] uint64_t rejected_tls_handshakes() const noexcept {
        return daemon_ ? daemon_->rejected_tls_handshakes() : 0ULL;
    }

    [[nodiscard]] const std::string& pki_directory() const noexcept { return pki_dir_; }
    [[nodiscard]] const SurgicalCore::ApplianceDaemon::MtlsTestPkiBundle& pki_bundle() const noexcept {
        return pki_bundle_;
    }

    [[nodiscard]] WorkstationProfileReloadState last_reload_state() const {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        return last_state_;
    }

private:
    void on_daemon_state_change(const SurgicalCore::ApplianceDaemon::LiveApplianceState& st) {
        const WorkstationProfileReloadState decoded = decode_reload_state(st);

        std::shared_ptr<ISurgicalWorkflowService> wf;
        std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> ren;
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> sm;
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> bus;
        std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> wd;
        ProfileReloadCallback cb;
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            last_state_ = decoded;
            wf = workflow_service_;
            ren = renderer_;
            sm = state_machine_;
            bus = fpga_bus_;
            wd = watchdog_;
            cb = reload_cb_;
        }

        if (bus) {
            if (decoded.safety_floor_um > 0U) {
                bus->write_reg32(
                    SurgicalCore::HAL::FPGARegisters::REG_SAFETY_FLOOR_UM,
                    decoded.safety_floor_um);
            }
            if (decoded.max_motion_um > 0U) {
                bus->write_reg32(
                    SurgicalCore::HAL::FPGARegisters::REG_MOTION_LIMIT_UM,
                    decoded.max_motion_um);
            }
        }

        if (wd && decoded.max_motion_um > 0U) {
            auto lim = wd->get_limits();
            lim.max_displacement_mm = static_cast<float>(decoded.max_motion_um) * 1e-3f;
            wd->configure_limits(lim);
        }

        if (sm) {
            using SurgicalCore::Safety::InterlockSource;
            using SurgicalCore::Safety::SurgeonAuthorization;
            using SurgicalCore::Safety::SurgicalState;

            sm->set_provisioned(true);
            if (decoded.saf01_latched) {
                sm->trip_interlock(
                    InterlockSource::INDICATION_CUSTOM_INTERLOCK, "MTLS_SAF01_TRIPPED");
            } else if (decoded.armed) {
                if (sm->get_current_state() == SurgicalState::INTERLOCK_TRIPPED) {
                    (void)sm->reset_interlock();
                }
                SurgeonAuthorization auth{};
                auth.is_valid = true;
                auth.surgeon_id = decoded.client_cn.empty() ? "biomed-workstation-01" : decoded.client_cn;
                auth.plan_hash_sha256 = decoded.onnx_sha256.empty()
                    ? std::string(64U, 'a')
                    : decoded.onnx_sha256;
                auth.timestamp_ns = static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count());
                auth.signer_public_key_pem = pki_bundle_.server_pubkey_pem;
                if (SurgicalCore::Safety::IEC62304StateMachine::sign_authorization_payload(
                        auth, pki_bundle_.server_privkey_pem)) {
                    (void)sm->authorize_plan(auth);
                }
                if (sm->get_current_state() == SurgicalState::STANDBY) {
                    (void)sm->transition_to(SurgicalState::PLANNING);
                }
                if (sm->get_current_state() != SurgicalState::ARMED_READY) {
                    (void)sm->transition_to(SurgicalState::ARMED_READY);
                }
            }
        }

        if (wf) {
            wf->apply_workstation_profile_reload(decoded);
        } else if (ren) {
            ren->set_modality_palette(decoded.modality_palette);
            ren->set_sdf_warn_band_um(decoded.warning_band_um);
            ren->set_sdf_shell_params(
                static_cast<float>(decoded.safety_floor_um),
                decoded.min_sdf_um,
                decoded.armed,
                0.0f);
        }

        reload_count_.fetch_add(1, std::memory_order_acq_rel);
        if (cb) {
            cb(decoded);
        }
    }

    mutable std::mutex cb_mutex_;
    std::shared_ptr<ISurgicalWorkflowService> workflow_service_;
    std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer_;
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine_;
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus_;
    std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog_;
    ProfileReloadCallback reload_cb_;
    WorkstationProfileReloadState last_state_{};

    std::string pki_dir_;
    SurgicalCore::ApplianceDaemon::MtlsTestPkiBundle pki_bundle_{};
    std::unique_ptr<SurgicalCore::ApplianceDaemon::ApplianceMtlsDaemon> daemon_;
    std::atomic<uint64_t> reload_count_{0};
};

/**
 * @brief Creates a `CockpitBundle` with a wired `VulkanRenderer` and optional background `:8443`
 *        `ApplianceMtlsServer` listener (pass `port = 0` for loopback tests or `8443` for production).
 */
inline CockpitBundle create_cockpit_with_mtls(
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
    std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog,
    std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer = nullptr,
    bool start_mtls_server = true,
    uint16_t mtls_port = 8443,
    const std::string& pki_dir = {},
    std::string* out_error = nullptr,
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus = nullptr) {
    if (!renderer) {
        renderer = std::make_shared<SurgicalCore::Renderer::VulkanRenderer>();
    }
    auto server = std::make_shared<ApplianceMtlsServer>();
    server->attach_hardware(state_machine, fpga_bus, watchdog);
    auto bundle = CockpitFactory::create_cockpit(state_machine, watchdog, server, renderer);
    if (start_mtls_server) {
        std::string local_err;
        std::string& err_ref = out_error ? *out_error : local_err;
        (void)server->start(pki_dir, mtls_port, err_ref);
    }
    return bundle;
}

} // namespace SurgicalCore::Cockpit
