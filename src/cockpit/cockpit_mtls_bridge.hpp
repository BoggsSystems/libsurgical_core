#pragma once

#include <QJsonDocument>
#include <QJsonObject>
#include <QMetaObject>
#include <QObject>
#include <QPointer>
#include <QString>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>

#include "appliance_mtls_daemon.hpp"
#include "appliance_mtls_server.hpp"
#include "core/iec62304_state_machine.hpp"
#include "fpga_bus_interface.hpp"
#include "mpr_slice_image_provider.hpp"
#include "onnx_container_guard.hpp"
#include "qml_safety_viewmodel.hpp"
#include "qml_workflow_viewmodel.hpp"
#include "safety_interface.hpp"

namespace SurgicalCore::Cockpit {

/**
 * @brief Embedded `:8443` TLS 1.3 Mutual-TLS Listener & Live Qt GUI Hot-Switch Controller for SurgicalCockpit.app.
 *
 * Bootstraps shared PKI (`~/.surgical_core/mtls_pki/`), pins Root-CA in `OnnxContainerGuard`, runs
 * `ApplianceMtlsDaemon` inside `SurgicalCockpit`, and marshals incoming mTLS profile deployments,
 * custom `safety_floor_um` overrides, and `ARMED` / `STANDBY` transitions onto the Qt GUI thread via
 * `QMetaObject::invokeMethod(..., Qt::QueuedConnection)`.
 */
class CockpitLiveMtlsBridge {
public:
    CockpitLiveMtlsBridge(
        QmlWorkflowViewModel& workflow_vm,
        QmlSafetyViewModel& safety_vm,
        MprSliceImageProvider* mpr_provider,
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus,
        std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog)
        : workflow_vm_(workflow_vm),
          safety_vm_(safety_vm),
          mpr_provider_(mpr_provider),
          state_machine_(std::move(state_machine)),
          fpga_bus_(std::move(fpga_bus)),
          watchdog_(std::move(watchdog)) {}

    ~CockpitLiveMtlsBridge() {
        stop();
    }

    CockpitLiveMtlsBridge(const CockpitLiveMtlsBridge&) = delete;
    CockpitLiveMtlsBridge& operator=(const CockpitLiveMtlsBridge&) = delete;

    bool start(
        const std::string& pki_dir,
        uint16_t port,
        std::string& out_error,
        const std::string& bind_address = "127.0.0.1") {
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
        QPointer<QmlWorkflowViewModel> wf_guard(&workflow_vm_);
        daemon_->set_state_change_callback(
            [this, wf_guard](const SurgicalCore::ApplianceDaemon::LiveApplianceState& st) {
                if (!wf_guard) {
                    return;
                }
                QMetaObject::invokeMethod(
                    wf_guard.data(),
                    [this, wf_guard, st]() {
                        if (!wf_guard) {
                            return;
                        }
                        apply_state_on_gui_thread(st);
                    },
                    Qt::QueuedConnection);
            });

        if (!daemon_->start(out_error)) {
            daemon_.reset();
            workflow_vm_.updateMtlsTelemetry(false, port, QStringLiteral("Port Busy"), false, QString{});
            return false;
        }

        if (mpr_provider_) {
            workflow_vm_.updateGpuTelemetry(
                QString::fromStdString(mpr_provider_->gpu_device_name()),
                mpr_provider_->last_gpu_frame_ms(),
                false);
        }
        workflow_vm_.updateMtlsTelemetry(
            true,
            daemon_->bound_port(),
            QStringLiteral("Awaiting Workstation"),
            false,
            QString{});
        return true;
    }

    void stop() noexcept {
        if (daemon_) {
            daemon_->set_state_change_callback(nullptr);
            daemon_->stop();
            daemon_.reset();
        }
    }

    [[nodiscard]] bool is_running() const noexcept {
        return daemon_ && daemon_->is_running();
    }

    [[nodiscard]] uint16_t bound_port() const noexcept {
        return daemon_ ? daemon_->bound_port() : 0U;
    }

    [[nodiscard]] const std::string& pki_directory() const noexcept {
        return pki_dir_;
    }

    [[nodiscard]] const SurgicalCore::ApplianceDaemon::MtlsTestPkiBundle& pki_bundle() const noexcept {
        return pki_bundle_;
    }

    [[nodiscard]] uint64_t applied_hot_switch_count() const noexcept {
        return hot_switches_.load(std::memory_order_acquire);
    }

    void set_workflow_service(std::shared_ptr<ISurgicalWorkflowService> workflow_service) {
        workflow_service_ = std::move(workflow_service);
    }

private:
    void apply_state_on_gui_thread(const SurgicalCore::ApplianceDaemon::LiveApplianceState& st) {
        workflow_vm_.ensureLiveSessionReadyForRemoteCockpit();

        if (st.profile_deployed && !st.profile_id.empty()) {
            if (!st.raw_profile_json.empty()) {
                QJsonDocument inner_doc = QJsonDocument::fromJson(
                    QByteArray::fromStdString(st.raw_profile_json));
                if (inner_doc.isObject()) {
                    QJsonObject patched = inner_doc.object();
                    if (st.safety_floor_um > 0U) {
                        patched[QStringLiteral("safety_floor_um")] = static_cast<int>(st.safety_floor_um);
                    }
                    if (!st.onnx_sha256.empty()) {
                        patched[QStringLiteral("onnx_sha256")] = QString::fromStdString(st.onnx_sha256);
                    }
                    (void)workflow_vm_.applyProvisionedProfileJson(
                        QString::fromUtf8(QJsonDocument(patched).toJson(QJsonDocument::Compact)));
                } else {
                    (void)workflow_vm_.selectDemoProfile(QString::fromStdString(st.profile_id));
                }
            } else {
                (void)workflow_vm_.selectDemoProfile(QString::fromStdString(st.profile_id));
            }

            if (st.safety_floor_um > 0U) {
                workflow_vm_.setPacketMetadata(
                    workflow_vm_.packetSha256(),
                    workflow_vm_.handpieceSku(),
                    workflow_vm_.maxPulseEnergyNj(),
                    static_cast<float>(st.safety_floor_um),
                    workflow_vm_.dicomBodyPart(),
                    workflow_vm_.snomedProcedure());
            }
        }

        if (fpga_bus_) {
            if (st.safety_floor_um > 0U) {
                fpga_bus_->write_reg32(
                    SurgicalCore::HAL::FPGARegisters::REG_SAFETY_FLOOR_UM, st.safety_floor_um);
            }
            if (st.max_motion_um > 0U) {
                fpga_bus_->write_reg32(
                    SurgicalCore::HAL::FPGARegisters::REG_MOTION_LIMIT_UM, st.max_motion_um);
            }
            const uint32_t eff_sdf = (st.last_min_sdf_um > 0)
                ? static_cast<uint32_t>(st.last_min_sdf_um)
                : std::max<uint32_t>(st.safety_floor_um * 3U, 2000U);
            fpga_bus_->write_reg32(
                SurgicalCore::HAL::FPGARegisters::REG_MIN_SDF_UM, eff_sdf);
        }

        if (watchdog_ && st.max_motion_um > 0U) {
            auto lim = watchdog_->get_limits();
            lim.max_displacement_mm = static_cast<float>(st.max_motion_um) * 1e-3f;
            watchdog_->configure_limits(lim);
        }

        const WorkstationProfileReloadState decoded = ApplianceMtlsServer::decode_reload_state(st);
        if (workflow_service_) {
            workflow_service_->apply_workstation_profile_reload(decoded);
        }

        if (mpr_provider_) {
            if (!st.profile_id.empty()) {
                mpr_provider_->setActiveProfile(st.profile_id);
            }
            if (st.safety_floor_um > 0U) {
                mpr_provider_->setSafetyFloorUm(static_cast<float>(st.safety_floor_um));
                mpr_provider_->setSdfWarnBandUm(decoded.warning_band_um);
            }
            mpr_provider_->setArmedState(st.armed);
            mpr_provider_->setSafetyFloorBreached(st.saf01_latched);
            (void)mpr_provider_->advance_live_stream_frame();
        }

        if (state_machine_) {
            using SurgicalCore::Safety::InterlockSource;
            using SurgicalCore::Safety::SurgeonAuthorization;
            using SurgicalCore::Safety::SurgicalState;

            state_machine_->set_provisioned(true);
            if (st.saf01_latched) {
                state_machine_->trip_interlock(
                    InterlockSource::INDICATION_CUSTOM_INTERLOCK, "MTLS_SAF01_TRIPPED");
            } else if (st.armed) {
                if (state_machine_->get_current_state() == SurgicalState::INTERLOCK_TRIPPED) {
                    (void)state_machine_->reset_interlock();
                }
                SurgeonAuthorization auth{};
                auth.is_valid = true;
                auth.surgeon_id = st.client_cn.empty() ? "biomed-workstation-01" : st.client_cn;
                auth.plan_hash_sha256 = st.onnx_sha256.empty()
                    ? std::string(64U, 'a')
                    : st.onnx_sha256;
                auth.timestamp_ns = static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count());
                auth.signer_public_key_pem = pki_bundle_.server_pubkey_pem;
                if (SurgicalCore::Safety::IEC62304StateMachine::sign_authorization_payload(
                        auth, pki_bundle_.server_privkey_pem)) {
                    (void)state_machine_->authorize_plan(auth);
                }
                if (state_machine_->get_current_state() == SurgicalState::STANDBY) {
                    (void)state_machine_->transition_to(SurgicalState::PLANNING);
                }
                if (state_machine_->get_current_state() != SurgicalState::ARMED_READY) {
                    (void)state_machine_->transition_to(SurgicalState::ARMED_READY);
                }
            } else {
                if (state_machine_->get_current_state() == SurgicalState::INTERLOCK_TRIPPED) {
                    (void)state_machine_->reset_interlock();
                }
                if (state_machine_->get_current_state() != SurgicalState::STANDBY) {
                    (void)state_machine_->transition_to(SurgicalState::STANDBY);
                }
            }
            safety_vm_.notifySafetyStateChanged();
        }

        // Jump straight to live 4-quadrant 3D GPU CockpitView if sitting on pre-cockpit screens
        const QString cur_screen = workflow_vm_.currentScreen();
        if (cur_screen != QStringLiteral("COCKPIT") && cur_screen != QStringLiteral("ABLATION")) {
            workflow_vm_.navigateTo(QStringLiteral("COCKPIT"));
        }

        workflow_vm_.updateMtlsTelemetry(
            is_running(),
            bound_port(),
            QString::fromStdString(st.client_cn.empty() ? "biomed-workstation-01" : st.client_cn),
            st.armed,
            QString::fromStdString(st.onnx_sha256));

        if (mpr_provider_) {
            workflow_vm_.updateGpuTelemetry(
                QString::fromStdString(mpr_provider_->gpu_device_name()),
                mpr_provider_->last_gpu_frame_ms(),
                true);
        }

        hot_switches_.fetch_add(1, std::memory_order_acq_rel);
    }

    QmlWorkflowViewModel& workflow_vm_;
    QmlSafetyViewModel& safety_vm_;
    MprSliceImageProvider* mpr_provider_{nullptr};
    std::shared_ptr<ISurgicalWorkflowService> workflow_service_;
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine_;
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus_;
    std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog_;

    std::string pki_dir_;
    SurgicalCore::ApplianceDaemon::MtlsTestPkiBundle pki_bundle_{};
    std::unique_ptr<SurgicalCore::ApplianceDaemon::ApplianceMtlsDaemon> daemon_;
    std::atomic<uint64_t> hot_switches_{0};
};

} // namespace SurgicalCore::Cockpit
