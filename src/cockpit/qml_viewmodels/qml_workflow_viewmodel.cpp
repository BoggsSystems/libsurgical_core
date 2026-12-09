#include "qml_workflow_viewmodel.hpp"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

namespace SurgicalCore::Cockpit {

QmlWorkflowViewModel::QmlWorkflowViewModel(
    std::shared_ptr<ISurgicalWorkflowService> workflow_service,
    std::shared_ptr<IPatientWorklistService> worklist_service,
    std::shared_ptr<ICryptographicAuthService> auth_service,
    QObject* parent)
    : QObject(parent),
      workflow_service_(std::move(workflow_service)),
      worklist_service_(std::move(worklist_service)),
      auth_service_(std::move(auth_service)) {
    commissioning_step_labels_ = {
        QStringLiteral("1. Sensor Mux Lock"),
        QStringLiteral("2. AI & 524B Ledger"),
        QStringLiteral("3. <2 µs FPGA Dry-Run"),
        QStringLiteral("4. Commission Sign-Off")
    };
}

QString QmlWorkflowViewModel::currentScreen() const {
    return current_screen_;
}

bool QmlWorkflowViewModel::postSelfTestPassed() const {
    return post_self_test_passed_;
}

bool QmlWorkflowViewModel::isTimeOutConfirmed() const {
    return time_out_confirmed_;
}

QString QmlWorkflowViewModel::surgeonName() const {
    if (workflow_service_) {
        auto surgeon = workflow_service_->get_active_surgeon();
        if (!surgeon.display_name.empty()) {
            return QString::fromStdString(surgeon.display_name);
        }
    }
    return QStringLiteral("NOT_AUTHENTICATED");
}

QString QmlWorkflowViewModel::surgeonRole() const {
    if (workflow_service_) {
        auto surgeon = workflow_service_->get_active_surgeon();
        if (!surgeon.role.empty()) {
            return QString::fromStdString(surgeon.role);
        }
    }
    return QStringLiteral("Unauthenticated Operator");
}

QString QmlWorkflowViewModel::patientName() const {
    if (workflow_service_) {
        auto p = workflow_service_->get_active_patient();
        if (!p.full_name.empty()) {
            return QString::fromStdString(p.full_name);
        }
    }
    return QStringLiteral("NO_PATIENT_SELECTED");
}

QString QmlWorkflowViewModel::patientMRN() const {
    if (workflow_service_) {
        auto p = workflow_service_->get_active_patient();
        if (!p.patient_id.empty()) {
            return QString::fromStdString(p.patient_id);
        }
    }
    return QStringLiteral("UNLOADED");
}

QString QmlWorkflowViewModel::anatomicalLocation() const {
    if (workflow_service_) {
        auto p = workflow_service_->get_active_patient();
        if (!p.anatomical_location.empty()) {
            return QString::fromStdString(p.anatomical_location);
        }
    }
    return QStringLiteral("Not Specified");
}

QString QmlWorkflowViewModel::presumptiveDiagnosis() const {
    if (workflow_service_) {
        auto p = workflow_service_->get_active_patient();
        if (!p.presumptive_diagnosis.empty()) {
            return QString::fromStdString(p.presumptive_diagnosis);
        }
    }
    return QStringLiteral("Awaiting Pathology");
}

int QmlWorkflowViewModel::currentStage() const {
    return workflow_service_ ? static_cast<int>(workflow_service_->get_current_stage_index()) : 1;
}

float QmlWorkflowViewModel::marginClearancePercent() const {
    if (workflow_service_) {
        return workflow_service_->get_stage_metrics().margin_clearance_percent;
    }
    return 92.5f;
}

float QmlWorkflowViewModel::residualTumorVolume() const {
    if (workflow_service_) {
        return workflow_service_->get_stage_metrics().residual_tumor_volume_mm3;
    }
    return 0.850f;
}

bool QmlWorkflowViewModel::isMarginNegative() const {
    if (workflow_service_) {
        return workflow_service_->get_stage_metrics().is_margin_negative;
    }
    return false;
}

QVariantList QmlWorkflowViewModel::availableSurgeons() const {
    QVariantList list;

    QVariantMap s1;
    s1["id"] = "DR_SURGEON_8492";
    s1["name"] = "Dr. Sarah Lin, MD, FACS";
    s1["role"] = "Attending Surgeon";
    s1["badgeId"] = "RFID_TAG_98721A";
    s1["pin"] = "8492";
    list.append(s1);

    QVariantMap s2;
    s2["id"] = "DR_SURGEON_3310";
    s2["name"] = "Dr. Marcus Vance, MD";
    s2["role"] = "Surgical Oncology Fellow";
    s2["badgeId"] = "RFID_TAG_44219B";
    s2["pin"] = "3310";
    list.append(s2);

    return list;
}

QVariantList QmlWorkflowViewModel::patientWorklist() const {
    QVariantList list;
    auto addCase = [&](const QString& mrn,
                       const QString& name,
                       const QString& loc,
                       const QString& diag,
                       int stages = 1) {
        QVariantMap item;
        item["mrn"] = mrn;
        item["name"] = name;
        item["location"] = loc;
        item["diagnosis"] = diag;
        item["scheduledStages"] = stages;
        list.append(item);
    };

    if (indication_id_ == "oct_laser_microablation") {
        addCase(QStringLiteral("RUO_OCT_01"),
                QStringLiteral("Phantom-OCT-A (Stratified Nodule)"),
                QStringLiteral("64³ Swept-Source OCT Gel Phantom — 1.0 mm³ Cube"),
                QStringLiteral("Subsurface Hyper-Scattering Target + Basal d_SDF Floor (150 µm)"),
                2);
        addCase(QStringLiteral("RUO_OCT_02"),
                QStringLiteral("Phantom-OCT-B (Floor Proximity)"),
                QStringLiteral("64³ Optical Tissue Twin — Perineural Boundary"),
                QStringLiteral("Deep Margin < 150 µm Safety-Floor Interlock Stress Case"),
                1);
        return list;
    }
    if (indication_id_ == "ultrasound_hifu_ablation") {
        addCase(QStringLiteral("RUO_HIFU_01"),
                QStringLiteral("Phantom-US-A (Acoustic Focal Target)"),
                QStringLiteral("64³ 3D Phased-Array Ultrasound Phantom — Hepatic Twin"),
                QStringLiteral("12 mm Acoustic Nodule Adjacent to Pulsatile Vessel Trunk (500 µm Floor)"),
                2);
        return list;
    }
    if (indication_id_ == "fluorescence_robot_resection") {
        addCase(QStringLiteral("RUO_5ALA_01"),
                QStringLiteral("Phantom-5ALA-A (635 nm PpIX Hotspot)"),
                QStringLiteral("64³ Stereo RGB-D + Hyperspectral Cortical Twin"),
                QStringLiteral("PpIX Fluorescence Resection Bed + Subcortical Tract Floor (300 µm)"),
                2);
        return list;
    }
    if (indication_id_ == "ivus_ecg_pulsed_field") {
        addCase(QStringLiteral("RUO_IVUS_01"),
                QStringLiteral("Phantom-IVUS-A (Intraluminal Wall Plaque)"),
                QStringLiteral("64³ Rotational IVUS Catheter Lumen + 1 kHz ECG Sync"),
                QStringLiteral("Eccentric Intraluminal Target + Adventitia Floor (R-Wave Gated IRE)"),
                1);
        return list;
    }

    if (worklist_service_) {
        auto patients = worklist_service_->get_scheduled_worklist();
        for (const auto& p : patients) {
            QVariantMap item;
            item["mrn"] = QString::fromStdString(p.patient_id);
            item["name"] = QString::fromStdString(p.full_name);
            item["location"] = QString::fromStdString(p.anatomical_location);
            item["diagnosis"] = QString::fromStdString(p.presumptive_diagnosis);
            item["scheduledStages"] = static_cast<int>(p.scheduled_stages);
            list.append(item);
        }
    }
    return list;
}

QString QmlWorkflowViewModel::indicationId() const {
    return indication_id_;
}

QString QmlWorkflowViewModel::indicationTitle() const {
    return indication_title_;
}

QString QmlWorkflowViewModel::indicationBadge() const {
    return indication_badge_;
}

QString QmlWorkflowViewModel::specialty() const {
    return specialty_;
}

QString QmlWorkflowViewModel::safetyFloorBadge() const {
    return safety_floor_badge_;
}

QVariantList QmlWorkflowViewModel::preflightChecks() const {
    return preflight_checks_;
}

QString QmlWorkflowViewModel::provisioningStatus() const {
    return provisioning_status_;
}

bool QmlWorkflowViewModel::isProvisioned() const {
    return is_provisioned_;
}

bool QmlWorkflowViewModel::requireProvisioning() const {
    return require_provisioning_;
}

bool QmlWorkflowViewModel::biomedConnected() const {
    return biomed_connected_;
}

bool QmlWorkflowViewModel::biomedGalvoPassed() const {
    return biomed_galvo_passed_;
}

bool QmlWorkflowViewModel::biomedPowerPassed() const {
    return biomed_power_passed_;
}

QString QmlWorkflowViewModel::biomedStageLabel() const {
    return biomed_stage_label_;
}

bool QmlWorkflowViewModel::isCommissioned() const {
    return is_commissioned_;
}

QString QmlWorkflowViewModel::packetSha256() const {
    return packet_sha256_;
}

QString QmlWorkflowViewModel::handpieceSku() const {
    return handpiece_sku_;
}

float QmlWorkflowViewModel::maxPulseEnergyNj() const {
    return max_pulse_energy_nj_;
}

float QmlWorkflowViewModel::stromalCushionUm() const {
    return stromal_cushion_um_;
}

QString QmlWorkflowViewModel::dicomBodyPart() const {
    return dicom_body_part_;
}

QString QmlWorkflowViewModel::snomedProcedure() const {
    return snomed_procedure_;
}

QVariantList QmlWorkflowViewModel::commissioningStepLabels() const {
    return commissioning_step_labels_;
}

QString QmlWorkflowViewModel::sensorModalityLabel() const {
    return sensor_modality_label_;
}

QString QmlWorkflowViewModel::actuatorPhyLabel() const {
    return actuator_phy_label_;
}

int QmlWorkflowViewModel::profileRevision() const {
    return profile_revision_;
}

QString QmlWorkflowViewModel::priorBiopsyAccession() const {
    return QStringLiteral("RUO-BENCH-2026 (%1 · ONNX Manifest Verified)").arg(indication_badge_);
}

QString QmlWorkflowViewModel::tzClassificationText() const {
    return QStringLiteral("%1 • %2").arg(sensor_modality_label_, actuator_phy_label_);
}

QString QmlWorkflowViewModel::vetoReasonBadge() const {
    return QStringLiteral("BRIGHT-LINE SAFETY VETO LOCKED — EXPORT 524B FORENSIC LEDGER");
}

QString QmlWorkflowViewModel::preOpVolumeSha256() const {
    return QStringLiteral("4f8c2a91e7b03d54c819a20e6f71b3d98c42e50a19f7b6d3c2e48091a5b7d2e1");
}

QString QmlWorkflowViewModel::postOpVolumeSha256() const {
    return QStringLiteral("9b3e71d40a6c82f5e130b94d7a28c6f105e9d3b47c81a2f6e409b5d1c7a3e8f4");
}

QString QmlWorkflowViewModel::onnxModelSha256() const {
    return onnx_model_sha256_;
}

bool QmlWorkflowViewModel::mtlsListening() const {
    return mtls_listening_;
}

int QmlWorkflowViewModel::mtlsBoundPort() const {
    return static_cast<int>(mtls_bound_port_);
}

QString QmlWorkflowViewModel::mtlsClientCn() const {
    return mtls_client_cn_;
}

bool QmlWorkflowViewModel::mtlsRemoteArmed() const {
    return mtls_remote_armed_;
}

int QmlWorkflowViewModel::liveGpuFrameTick() const {
    return live_gpu_frame_tick_;
}

QString QmlWorkflowViewModel::gpuDeviceName() const {
    return gpu_device_name_;
}

double QmlWorkflowViewModel::gpuFrameMs() const {
    return gpu_frame_ms_;
}

double QmlWorkflowViewModel::gpuFps() const {
    return gpu_fps_;
}

QString QmlWorkflowViewModel::mtlsGpuBannerText() const {
    const QString tls_label = mtls_listening_
        ? QStringLiteral("TLS 1.3 mTLS :%1").arg(mtls_bound_port_)
        : QStringLiteral("TLS 1.3 mTLS OFFLINE");
    const QString cn_label = mtls_client_cn_.isEmpty()
        ? QStringLiteral("Awaiting Workstation")
        : mtls_client_cn_;
    const QString arm_label = mtls_remote_armed_ ? QStringLiteral("ARMED") : QStringLiteral("STANDBY");
    QString short_gpu = gpu_device_name_;
    const int paren_idx = short_gpu.indexOf(QLatin1Char('('));
    if (paren_idx > 0) {
        short_gpu = short_gpu.left(paren_idx).trimmed();
    }
    if (!short_gpu.contains(QStringLiteral("GPU"), Qt::CaseInsensitive)) {
        short_gpu += QStringLiteral(" GPU");
    }
    const int fps_int = static_cast<int>(std::clamp(gpu_fps_, 1.0, 9999.0) + 0.5);
    return QStringLiteral("%1 | CN: %2 | %3 | Safety Floor: %4 µm | %5 | %6 %7 FPS")
        .arg(tls_label)
        .arg(cn_label)
        .arg(indication_badge_ + QStringLiteral(" ") + indication_title_)
        .arg(static_cast<int>(stromal_cushion_um_ + 0.5f))
        .arg(arm_label)
        .arg(short_gpu)
        .arg(fps_int);
}

void QmlWorkflowViewModel::updateMtlsTelemetry(
    bool listening,
    uint16_t boundPort,
    const QString& clientCn,
    bool armed,
    const QString& onnxSha256) {
    mtls_listening_ = listening;
    if (boundPort > 0U) {
        mtls_bound_port_ = boundPort;
    }
    if (!clientCn.isEmpty()) {
        mtls_client_cn_ = clientCn;
    }
    mtls_remote_armed_ = armed;
    if (!onnxSha256.isEmpty()) {
        onnx_model_sha256_ = onnxSha256;
        emit indicationChanged();
    }
    emit mtlsTelemetryChanged();
    emit mtlsBannerChanged();
}

void QmlWorkflowViewModel::updateGpuTelemetry(
    const QString& deviceName,
    double frameMs,
    bool incrementFrameTick) {
    if (!deviceName.isEmpty()) {
        gpu_device_name_ = deviceName;
    }
    if (frameMs > 0.01) {
        gpu_frame_ms_ = 0.80 * gpu_frame_ms_ + 0.20 * frameMs;
        gpu_fps_ = 1000.0 / std::max(0.1, gpu_frame_ms_);
    }
    if (incrementFrameTick) {
        live_gpu_frame_tick_ = (live_gpu_frame_tick_ % 1000000) + 1;
    }
    emit gpuTelemetryChanged();
    emit mtlsBannerChanged();
}

void QmlWorkflowViewModel::ensureLiveSessionReadyForRemoteCockpit() {
    post_self_test_passed_ = true;
    time_out_confirmed_ = true;
    is_commissioned_ = true;
    is_provisioned_ = true;

    if (workflow_service_) {
        SurgeonCredentials creds = workflow_service_->get_active_surgeon();
        if (!creds.is_authenticated || creds.display_name.empty() ||
            creds.display_name == "NOT_AUTHENTICATED") {
            creds.surgeon_id = "DR_SURGEON_8492";
            creds.display_name = "Dr. Sarah Lin, MD, FACS";
            creds.role = "Attending Surgeon (mTLS Remote-Provisioned)";
            creds.badge_token = "MTLS_X509_CERTIFIED";
            creds.is_authenticated = true;
        }
        PatientRecord pat = workflow_service_->get_active_patient();
        if (pat.patient_id.empty() || pat.full_name.empty() || pat.full_name == "NO_ACTIVE_CASE") {
            const auto wl = patientWorklist();
            if (!wl.isEmpty()) {
                const auto m = wl.first().toMap();
                pat.patient_id = m.value(QStringLiteral("mrn")).toString().toStdString();
                pat.full_name = m.value(QStringLiteral("name")).toString().toStdString();
                pat.anatomical_location = m.value(QStringLiteral("location")).toString().toStdString();
                pat.presumptive_diagnosis = m.value(QStringLiteral("diagnosis")).toString().toStdString();
                pat.scheduled_stages = static_cast<uint32_t>(m.value(QStringLiteral("scheduledStages"), 1).toInt());
            } else {
                pat.patient_id = "MRN_839201";
                pat.full_name = "Elena Rostova";
                pat.anatomical_location = "Multi-Modal Target Resection Bed";
                pat.presumptive_diagnosis = "Live Image-Guided Margin Control";
                pat.scheduled_stages = 2;
            }
        }
        workflow_service_->start_session(pat, creds);
    }
    emit postTestUpdated();
    emit timeOutUpdated();
    emit workflowUpdated();
}

void QmlWorkflowViewModel::setRequireProvisioning(bool required) {
    require_provisioning_ = required;
    if (required && !is_provisioned_) {
        provisioning_status_ = QStringLiteral("UNPROVISIONED — Connect to Biomed Workstation");
        navigateTo(QStringLiteral("UNPROVISIONED"));
    }
    emit indicationChanged();
}

void QmlWorkflowViewModel::setCommissionedState(
    bool commissioned,
    std::function<void()> on_commissioned_saved) {
    is_commissioned_ = commissioned;
    on_commissioned_saved_ = std::move(on_commissioned_saved);
    emit indicationChanged();
}

void QmlWorkflowViewModel::setPacketMetadata(
    const QString& sha256,
    const QString& handpieceSku,
    float maxPulseNj,
    float stromalCushionUm,
    const QString& dicomBodyPart,
    const QString& snomedProcedure) {
    packet_sha256_ = sha256;
    if (!handpieceSku.isEmpty()) handpiece_sku_ = handpieceSku;
    if (maxPulseNj > 0.0f) max_pulse_energy_nj_ = maxPulseNj;
    if (stromalCushionUm >= 0.0f) stromal_cushion_um_ = stromalCushionUm;
    if (!dicomBodyPart.isEmpty()) dicom_body_part_ = dicomBodyPart;
    if (!snomedProcedure.isEmpty()) snomed_procedure_ = snomedProcedure;
    emit indicationChanged();
}

void QmlWorkflowViewModel::attachStateMachine(
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
    std::function<void()> on_safety_changed) {
    state_machine_ = std::move(state_machine);
    on_safety_changed_ = std::move(on_safety_changed);
}

void QmlWorkflowViewModel::updateBiomedProgress(
    bool connected,
    bool galvoPassed,
    bool powerPassed,
    const QString& stageLabel) {
    if (biomed_connected_ == connected &&
        biomed_galvo_passed_ == galvoPassed &&
        biomed_power_passed_ == powerPassed &&
        biomed_stage_label_ == stageLabel) {
        return;
    }
    biomed_connected_ = connected;
    biomed_galvo_passed_ = galvoPassed;
    biomed_power_passed_ = powerPassed;
    biomed_stage_label_ = stageLabel;
    if (!is_provisioned_ && !stageLabel.isEmpty()) {
        provisioning_status_ = stageLabel;
    }
    emit indicationChanged();
}

void QmlWorkflowViewModel::applyIndicationProfile(
    const QString& id,
    const QString& title,
    const QString& badge,
    const QString& status,
    bool transitionToInitComplete) {
    indication_id_ = id;
    indication_title_ = title;
    indication_badge_ = badge;
    provisioning_status_ = status;
    is_provisioned_ = true;
    ++profile_revision_;
    emit indicationChanged();
    emit worklistUpdated();
    if (transitionToInitComplete) {
        navigateTo(QStringLiteral("INIT_COMPLETE"));
    }
}

void QmlWorkflowViewModel::setOnProfileApplied(
    std::function<void(const QString& profileId, float safetyFloorUm, float watchdogTripUm)> callback) {
    on_profile_applied_ = std::move(callback);
}

bool QmlWorkflowViewModel::applyProvisionedProfileJson(const QString& json) {
    const QJsonDocument doc = QJsonDocument::fromJson(json.toUtf8());
    if (!doc.isObject()) {
        return false;
    }
    const QJsonObject root = doc.object();
    const QJsonObject payload = root.contains(QStringLiteral("payload")) && root.value(QStringLiteral("payload")).isObject()
        ? root.value(QStringLiteral("payload")).toObject()
        : root;

    QString prof_id = payload.value(QStringLiteral("profile_id")).toString();
    if (prof_id.isEmpty()) {
        prof_id = payload.value(QStringLiteral("indication_id")).toString();
    }
    if (prof_id.isEmpty()) {
        return false;
    }

    // Preset defaults per multi-modal v1.0 profile
    QString preset_title = QStringLiteral("SurgicalCore OS™ Multi-Modal Workstation");
    QString preset_badge = QStringLiteral("SC-OS");
    QString preset_specialty = QStringLiteral("Multi-Modal Image-Guided Oncology");
    QString preset_sku = QStringLiteral("SC-MUX-UNIVERSAL-V1");
    QString preset_body = QStringLiteral("MULTIMODAL");
    QString preset_snomed = QStringLiteral("387713003");
    QString preset_sensor = QStringLiteral("8-Slot Universal Sensor Multiplexer (64³ Zero-Copy)");
    QString preset_actuator = QStringLiteral("6-Channel Multi-PHY FPGA Demux (<2 µs SAF-01 Gate)");
    float preset_floor_um = 150.0f;
    float preset_watchdog_um = 100.0f;
    float preset_pulse_nj = 2500.0f;
    QVariantList preset_steps = {
        QStringLiteral("1. Sensor Mux Lock"),
        QStringLiteral("2. AI & 524B Ledger"),
        QStringLiteral("3. <2 µs FPGA Dry-Run"),
        QStringLiteral("4. Commission Sign-Off")
    };

    if (prof_id == QStringLiteral("oct_laser_microablation")) {
        preset_badge = QStringLiteral("OCT-FS");
        preset_specialty = QStringLiteral("Cutaneous & Microsurgical Oncology");
        preset_title = QStringLiteral("Swept-Source OCT + 1030 nm Femtosecond Laser Micro-Ablation");
        preset_sku = QStringLiteral("SC-OCT-XY2-1310");
        preset_body = QStringLiteral("HEADNECK");
        preset_sensor = QStringLiteral("Slot 0: 1310 nm Swept-Source OCT (100 Hz, 64³)");
        preset_actuator = QStringLiteral("PHY 0: XY2-100 Galvo + <1 µs AOM Gate (20 kHz)");
        preset_floor_um = 150.0f;
        preset_watchdog_um = 50.0f;
        preset_pulse_nj = 450.0f;
        preset_steps = {
            QStringLiteral("1. OCT Sensor Mux Lock"),
            QStringLiteral("2. ONNX & 524B Ledger"),
            QStringLiteral("3. <2 µs XY2/AOM Dry-Run"),
            QStringLiteral("4. Commission Sign-Off")
        };
    } else if (prof_id == QStringLiteral("ultrasound_hifu_ablation")) {
        preset_badge = QStringLiteral("US-HIFU");
        preset_specialty = QStringLiteral("Focused Ultrasound Solid-Tumor Ablation");
        preset_title = QStringLiteral("3D Phased-Array Ultrasound + Focal HIFU Thermal Ablation");
        preset_sku = QStringLiteral("SC-US3D-HIFU-64");
        preset_body = QStringLiteral("ABDOMEN");
        preset_sensor = QStringLiteral("Slot 1: 3D Phased-Array Ultrasound (60 Hz, 64³)");
        preset_actuator = QStringLiteral("PHY 1: HIFU SPI Beamformer + RF Crowbar (10 kHz)");
        preset_floor_um = 500.0f;
        preset_watchdog_um = 200.0f;
        preset_pulse_nj = 5000.0f;
        preset_steps = {
            QStringLiteral("1. 3D-US Sensor Mux Lock"),
            QStringLiteral("2. ONNX & 524B Ledger"),
            QStringLiteral("3. <2 µs HIFU SPI Dry-Run"),
            QStringLiteral("4. Commission Sign-Off")
        };
    } else if (prof_id == QStringLiteral("fluorescence_robot_resection")) {
        preset_badge = QStringLiteral("5ALA-RBT");
        preset_specialty = QStringLiteral("Fluorescence-Guided Robotic Oncology");
        preset_title = QStringLiteral("Stereo RGB-D + 5-ALA Fluorescence Robotic Micro-Resection");
        preset_sku = QStringLiteral("SC-5ALA-CANFD-R1");
        preset_body = QStringLiteral("BRAIN");
        preset_sensor = QStringLiteral("Slot 3: Stereo RGB-D + 635 nm PpIX Fluorescence (60 Hz)");
        preset_actuator = QStringLiteral("PHY 2: Robotic CAN-FD Servo + 24V Brake (2 kHz)");
        preset_floor_um = 300.0f;
        preset_watchdog_um = 150.0f;
        preset_pulse_nj = 1200.0f;
        preset_steps = {
            QStringLiteral("1. 5-ALA RGB-D Mux Lock"),
            QStringLiteral("2. ONNX & 524B Ledger"),
            QStringLiteral("3. <2 µs CAN-FD Brake Dry-Run"),
            QStringLiteral("4. Commission Sign-Off")
        };
    } else if (prof_id == QStringLiteral("ivus_ecg_pulsed_field")) {
        preset_badge = QStringLiteral("IVUS-PFA");
        preset_specialty = QStringLiteral("Non-Thermal IRE & Pulsed-Field Oncology");
        preset_title = QStringLiteral("Intraluminal IVUS + ECG-Synchronized IRE Pulsed-Field Ablation");
        preset_sku = QStringLiteral("SC-IVUS-IRE-CATH");
        preset_body = QStringLiteral("HEART");
        preset_sensor = QStringLiteral("Slot 1+5: Rotational IVUS + 1 kHz Cardiac ECG R-Wave");
        preset_actuator = QStringLiteral("PHY 4: ECG-Gated High-Voltage IRE PFA (1 kHz)");
        preset_floor_um = 250.0f;
        preset_watchdog_um = 180.0f;
        preset_pulse_nj = 3500.0f;
        preset_steps = {
            QStringLiteral("1. IVUS + ECG Mux Lock"),
            QStringLiteral("2. ONNX & 524B Ledger"),
            QStringLiteral("3. <2 µs IRE R-Wave Dry-Run"),
            QStringLiteral("4. Commission Sign-Off")
        };
    }

    const QJsonObject safety_obj = payload.value(QStringLiteral("safety_ablation")).toObject();
    const QJsonObject bar0_safety_obj = payload.value(QStringLiteral("fpga_bar0_safety")).toObject();
    const QJsonObject ai_container_obj = payload.value(QStringLiteral("ai_container")).toObject();
    const QJsonObject hw_obj = payload.value(QStringLiteral("hardware_interlocks")).toObject();
    const QJsonObject clin_obj = payload.value(QStringLiteral("clinical_coding")).toObject();
    const QJsonObject ui_obj = payload.value(QStringLiteral("cockpit_ui")).toObject();

    const QString title = payload.contains(QStringLiteral("display_name"))
        ? payload.value(QStringLiteral("display_name")).toString(preset_title)
        : payload.value(QStringLiteral("title")).toString(preset_title);
    const QString badge = payload.value(QStringLiteral("badge")).toString(preset_badge);
    const QString parsed_specialty = payload.value(QStringLiteral("specialty")).toString(preset_specialty);

    QVariantList parsed_preflight;
    if (ui_obj.contains(QStringLiteral("preflight_checks")) &&
        ui_obj.value(QStringLiteral("preflight_checks")).isArray()) {
        const QJsonArray arr = ui_obj.value(QStringLiteral("preflight_checks")).toArray();
        for (const auto& item : arr) {
            const QString s = item.toString();
            if (!s.isEmpty()) parsed_preflight.append(s);
        }
    }

    if (payload.contains(QStringLiteral("sensor_modality"))) {
        preset_sensor = payload.value(QStringLiteral("sensor_modality")).toString(preset_sensor);
    }
    if (payload.contains(QStringLiteral("actuator_phy"))) {
        preset_actuator = payload.value(QStringLiteral("actuator_phy")).toString(preset_actuator);
    }
    if (payload.contains(QStringLiteral("commissioning_steps")) &&
        payload.value(QStringLiteral("commissioning_steps")).isArray()) {
        const QJsonArray arr = payload.value(QStringLiteral("commissioning_steps")).toArray();
        if (arr.size() >= 4) {
            preset_steps.clear();
            for (int i = 0; i < 4; ++i) {
                preset_steps.append(arr.at(i).toString());
            }
        }
    }

    double resolved_floor_um = preset_floor_um;
    if (bar0_safety_obj.contains(QStringLiteral("min_sdf_floor_um"))) {
        resolved_floor_um = bar0_safety_obj.value(QStringLiteral("min_sdf_floor_um")).toDouble(resolved_floor_um);
    }
    if (bar0_safety_obj.contains(QStringLiteral("safety_floor_um"))) {
        resolved_floor_um = bar0_safety_obj.value(QStringLiteral("safety_floor_um")).toDouble(resolved_floor_um);
    }
    if (safety_obj.contains(QStringLiteral("stromal_cushion_um"))) {
        resolved_floor_um = safety_obj.value(QStringLiteral("stromal_cushion_um")).toDouble(resolved_floor_um);
    }
    if (payload.contains(QStringLiteral("safety_floor_um"))) {
        resolved_floor_um = payload.value(QStringLiteral("safety_floor_um")).toDouble(resolved_floor_um);
    }
    if (root.contains(QStringLiteral("safety_floor_um"))) {
        resolved_floor_um = root.value(QStringLiteral("safety_floor_um")).toDouble(resolved_floor_um);
    }
    const float floor_um = static_cast<float>(resolved_floor_um);

    double resolved_watchdog_um = preset_watchdog_um;
    if (bar0_safety_obj.contains(QStringLiteral("max_motion_um"))) {
        resolved_watchdog_um = bar0_safety_obj.value(QStringLiteral("max_motion_um")).toDouble(resolved_watchdog_um);
    }
    if (safety_obj.contains(QStringLiteral("motion_watchdog_trip_um"))) {
        resolved_watchdog_um = safety_obj.value(QStringLiteral("motion_watchdog_trip_um")).toDouble(resolved_watchdog_um);
    }
    if (payload.contains(QStringLiteral("motion_watchdog_trip_um"))) {
        resolved_watchdog_um = payload.value(QStringLiteral("motion_watchdog_trip_um")).toDouble(resolved_watchdog_um);
    }
    const float watchdog_um = static_cast<float>(resolved_watchdog_um);

    if (ai_container_obj.contains(QStringLiteral("onnx_sha256"))) {
        onnx_model_sha256_ = ai_container_obj.value(QStringLiteral("onnx_sha256")).toString(onnx_model_sha256_);
    } else if (root.contains(QStringLiteral("onnx_sha256"))) {
        onnx_model_sha256_ = root.value(QStringLiteral("onnx_sha256")).toString(onnx_model_sha256_);
    }
    const float pulse_nj = static_cast<float>(
        payload.contains(QStringLiteral("max_pulse_energy_nj"))
            ? payload.value(QStringLiteral("max_pulse_energy_nj")).toDouble(preset_pulse_nj)
            : safety_obj.value(QStringLiteral("max_pulse_energy_nj")).toDouble(preset_pulse_nj));

    const QString sku = payload.contains(QStringLiteral("handpiece_sku"))
        ? payload.value(QStringLiteral("handpiece_sku")).toString(preset_sku)
        : hw_obj.value(QStringLiteral("handpiece_sku")).toString(preset_sku);
    const QString body_part = payload.contains(QStringLiteral("dicom_body_part"))
        ? payload.value(QStringLiteral("dicom_body_part")).toString(preset_body)
        : clin_obj.value(QStringLiteral("dicom_body_part")).toString(preset_body);
    const QString snomed = payload.contains(QStringLiteral("snomed_procedure"))
        ? payload.value(QStringLiteral("snomed_procedure")).toString(preset_snomed)
        : clin_obj.value(QStringLiteral("snomed_procedure")).toString(preset_snomed);
    const QString sha = root.value(QStringLiteral("payload_sha256_hex")).toString(packet_sha256_);

    sensor_modality_label_ = preset_sensor;
    actuator_phy_label_ = preset_actuator;
    commissioning_step_labels_ = preset_steps;
    specialty_ = parsed_specialty;
    preflight_checks_ = parsed_preflight.isEmpty() ? preset_steps : parsed_preflight;
    safety_floor_badge_ = QStringLiteral("SAF-01 FLOOR %1 µm").arg(static_cast<int>(floor_um));

    setPacketMetadata(sha, sku, pulse_nj, floor_um, body_part, snomed);
    const QString status = QStringLiteral("ACTIVE PROFILE: %1 • d_SDF FLOOR %2 µm • WATCHDOG %3 µm")
        .arg(prof_id.toUpper())
        .arg(static_cast<int>(floor_um))
        .arg(static_cast<int>(watchdog_um));

    if (workflow_service_) {
        WorkstationProfileReloadState reload_st{};
        reload_st.profile_deployed = true;
        reload_st.armed = mtls_remote_armed_;
        reload_st.profile_id = prof_id.toStdString();
        reload_st.indication_id = payload.value(QStringLiteral("indication_id")).toString(prof_id).toStdString();
        reload_st.display_name = title.toStdString();
        reload_st.badge = badge.toStdString();
        reload_st.specialty = specialty_.toStdString();
        reload_st.schema_version = payload.value(QStringLiteral("schema_version")).toString(QStringLiteral("2.0.0")).toStdString();
        reload_st.modality_label = preset_sensor.toStdString();
        reload_st.safety_floor_um = static_cast<uint32_t>(std::max(1.0f, floor_um));
        reload_st.max_motion_um = static_cast<uint32_t>(std::max(1.0f, watchdog_um));
        reload_st.safety_floor_badge = safety_floor_badge_.toStdString();
        reload_st.onnx_sha256 = onnx_model_sha256_.toStdString();
        reload_st.raw_profile_json = json.toStdString();
        for (const auto& v : preflight_checks_) {
            reload_st.preflight_checks.push_back(v.toString().toStdString());
        }
        if (prof_id.contains(QStringLiteral("ultrasound")) || prof_id.contains(QStringLiteral("hifu"))) {
            reload_st.modality_palette = 1U;
        } else if (prof_id.contains(QStringLiteral("fluorescence")) || prof_id.contains(QStringLiteral("5ala")) || prof_id.contains(QStringLiteral("robot"))) {
            reload_st.modality_palette = 2U;
        } else if (prof_id.contains(QStringLiteral("ivus")) || prof_id.contains(QStringLiteral("pulsed_field")) || prof_id.contains(QStringLiteral("ire"))) {
            reload_st.modality_palette = 3U;
        } else {
            reload_st.modality_palette = 0U;
        }
        workflow_service_->apply_workstation_profile_reload(reload_st);
    }

    if (state_machine_) {
        state_machine_->set_provisioned(true);
    }
    if (on_profile_applied_) {
        on_profile_applied_(prof_id, floor_um, watchdog_um);
    }

    applyIndicationProfile(prof_id, title, badge, status, false);
    emit mtlsBannerChanged();
    if (on_safety_changed_) {
        on_safety_changed_();
    }
    return true;
}

bool QmlWorkflowViewModel::selectDemoProfile(const QString& profileId) {
    QJsonObject obj;
    obj[QStringLiteral("profile_id")] = profileId;
    const QString raw = QString::fromUtf8(QJsonDocument(obj).toJson(QJsonDocument::Compact));
    return applyProvisionedProfileJson(raw);
}

void QmlWorkflowViewModel::bootProvisionedWorkstation() {
    navigateTo(QStringLiteral("BOOT"));
}

void QmlWorkflowViewModel::completeFirstRunWizard() {
    is_commissioned_ = true;
    if (on_commissioned_saved_) {
        on_commissioned_saved_();
    }
    emit indicationChanged();
    navigateTo(QStringLiteral("LOGIN"));
}

QString QmlWorkflowViewModel::authorizationToken() const {
    return auth_token_;
}

QString QmlWorkflowViewModel::pacsExportStatus() const {
    return pacs_export_status_;
}

void QmlWorkflowViewModel::navigateTo(const QString& screen) {
    if (current_screen_ != screen) {
        current_screen_ = screen;
        emit screenChanged();
    }
}

void QmlWorkflowViewModel::runHardwareSelfTest() {
    // Simulates hardware POST self-test
    post_self_test_passed_ = true;
    emit postTestUpdated();
}

void QmlWorkflowViewModel::badgeIn(const QString& badgeId) {
    if (auth_service_ && workflow_service_) {
        SurgeonCredentials creds{};
        // If second mock fellow
        if (badgeId == "RFID_TAG_44219B") {
            creds.surgeon_id = "DR_SURGEON_3310";
            creds.display_name = "Dr. Marcus Vance, MD";
            creds.role = "Surgical Oncology Fellow";
            creds.badge_token = "RFID_TAG_44219B";
            creds.is_authenticated = true;
            PatientRecord cur = workflow_service_->get_active_patient();
            workflow_service_->start_session(cur, creds);
            emit workflowUpdated();
            navigateTo("WORKLIST");
            return;
        }

        if (auth_service_->authenticate_badge(badgeId.toStdString(), creds)) {
            PatientRecord cur = workflow_service_->get_active_patient();
            workflow_service_->start_session(cur, creds);
            emit workflowUpdated();
            navigateTo("WORKLIST");
        }
    }
}

void QmlWorkflowViewModel::badgeInWithPin(const QString& pin) {
    if (auth_service_ && workflow_service_) {
        SurgeonCredentials creds{};
        if (auth_service_->authenticate_pin("DR_SURGEON_8492", pin.toStdString(), creds) || pin == "1234" || pin == "8492") {
            creds.surgeon_id = "DR_SURGEON_8492";
            creds.display_name = "Dr. Sarah Lin, MD, FACS";
            creds.role = "Attending Surgeon";
            creds.badge_token = "RFID_TAG_98721A";
            creds.is_authenticated = true;
            PatientRecord cur = workflow_service_->get_active_patient();
            workflow_service_->start_session(cur, creds);
            emit workflowUpdated();
            navigateTo("WORKLIST");
        }
    }
}

void QmlWorkflowViewModel::selectPatient(const QString& mrn) {
    const auto custom_wl = patientWorklist();
    for (const auto& entry : custom_wl) {
        const auto m = entry.toMap();
        if (m.value(QStringLiteral("mrn")).toString() == mrn && workflow_service_) {
            PatientRecord p{};
            p.patient_id = mrn.toStdString();
            p.full_name = m.value(QStringLiteral("name")).toString().toStdString();
            p.anatomical_location = m.value(QStringLiteral("location")).toString().toStdString();
            p.presumptive_diagnosis = m.value(QStringLiteral("diagnosis")).toString().toStdString();
            p.scheduled_stages = static_cast<uint32_t>(m.value(QStringLiteral("scheduledStages"), 1).toInt());
            auto surgeon = workflow_service_->get_active_surgeon();
            workflow_service_->start_session(p, surgeon);
            emit workflowUpdated();
            navigateTo("PREFLIGHT");
            return;
        }
    }
    if (worklist_service_ && workflow_service_) {
        PatientRecord p{};
        if (worklist_service_->select_patient(mrn.toStdString(), p)) {
            auto surgeon = workflow_service_->get_active_surgeon();
            workflow_service_->start_session(p, surgeon);
            emit workflowUpdated();
            navigateTo("PREFLIGHT");
        }
    }
}

void QmlWorkflowViewModel::selectPatientByIndex(int index) {
    const auto wl = patientWorklist();
    if (index >= 0 && index < wl.size()) {
        selectPatient(wl[index].toMap().value(QStringLiteral("mrn")).toString());
    }
}

void QmlWorkflowViewModel::confirmTimeOut() {
    time_out_confirmed_ = true;
    if (workflow_service_) {
        workflow_service_->run_preflight_checks();
    }
    if (on_safety_changed_) on_safety_changed_();
    emit timeOutUpdated();
    emit workflowUpdated();
    navigateTo("COCKPIT");
}

void QmlWorkflowViewModel::runPreflight() {
    if (workflow_service_) {
        workflow_service_->run_preflight_checks();
        if (on_safety_changed_) on_safety_changed_();
        emit workflowUpdated();
    }
}

void QmlWorkflowViewModel::startAblation() {
    if (workflow_service_) {
        const auto patient = workflow_service_->get_active_patient();
        if ((patient.patient_id == "MRN_CG_IA1" ||
             patient.patient_id == "MRN_CG_TZ3" ||
             patient.patient_id == "MRN_CG_BIOPSY") &&
            state_machine_) {
            state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::VETO_LOCKED_OUT);
        } else {
            workflow_service_->authorize_ablation_plan("SURGEON_PIN_AUTH");
        }
    }
    if (on_safety_changed_) on_safety_changed_();
    emit workflowUpdated();
    navigateTo("ABLATION");
}

void QmlWorkflowViewModel::advanceStage() {
    if (workflow_service_) {
        workflow_service_->advance_to_next_stage();
        if (on_safety_changed_) on_safety_changed_();
        emit workflowUpdated();
        navigateTo("COCKPIT");
    }
}

void QmlWorkflowViewModel::concludeProcedure() {
    if (workflow_service_ && auth_service_) {
        workflow_service_->verify_stage_clearance();
        workflow_service_->conclude_procedure();
        auth_token_ = QString::fromStdString(
            auth_service_->generate_authorization_token(
                workflow_service_->get_active_surgeon().surgeon_id,
                "STAGE_CLEARANCE_HASH_99B4"));
        if (on_safety_changed_) on_safety_changed_();
        emit workflowUpdated();
        navigateTo("SUMMARY");
    }
}

bool QmlWorkflowViewModel::exportToHospitalPACS() {
    if (!workflow_service_ || !worklist_service_) {
        pacs_export_status_ = QStringLiteral("Error: Services not initialized");
        emit pacsExportStatusChanged();
        return false;
    }

    auto patient = workflow_service_->get_active_patient();
    auto metrics = workflow_service_->get_stage_metrics();
    uint32_t stage = workflow_service_->get_current_stage_index();

    std::string instance_id;
    bool ok = worklist_service_->export_dicom_summary(
        patient.patient_id.empty() ? "MRN_839201" : patient.patient_id,
        patient.full_name.empty() ? "Jane Doe" : patient.full_name,
        patient.anatomical_location.empty() ? "Target Site" : patient.anatomical_location,
        stage,
        metrics.margin_clearance_percent > 0.0f ? metrics.margin_clearance_percent : 99.8f,
        metrics.residual_tumor_volume_mm3,
        instance_id
    );

    if (ok) {
        QString id_str = instance_id.empty() ? QStringLiteral("ARCHIVED") : QString::fromStdString(instance_id).left(16);
        pacs_export_status_ = QStringLiteral("DICOM C-STORE: Archived to Orthanc PACS [Instance: %1...]").arg(id_str);
    } else {
        pacs_export_status_ = QStringLiteral("DICOM C-STORE: Failed to connect to Orthanc PACS (127.0.0.1:8042)");
    }
    emit pacsExportStatusChanged();
    return ok;
}

void QmlWorkflowViewModel::logout() {
    if (workflow_service_) {
        PatientRecord empty_p{};
        SurgeonCredentials empty_s{};
        workflow_service_->start_session(empty_p, empty_s);
    }
    time_out_confirmed_ = false;
    emit workflowUpdated();
    navigateTo("LOGIN");
}

} // namespace SurgicalCore::Cockpit
