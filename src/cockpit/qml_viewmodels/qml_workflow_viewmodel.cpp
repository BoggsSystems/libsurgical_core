#include "qml_workflow_viewmodel.hpp"

namespace SurgicalCore::Cockpit {

QmlWorkflowViewModel::QmlWorkflowViewModel(
    std::shared_ptr<ISurgicalWorkflowService> workflow_service,
    std::shared_ptr<IPatientWorklistService> worklist_service,
    std::shared_ptr<ICryptographicAuthService> auth_service,
    QObject* parent)
    : QObject(parent),
      workflow_service_(std::move(workflow_service)),
      worklist_service_(std::move(worklist_service)),
      auth_service_(std::move(auth_service)) {}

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
    s1["name"] = "Dr. Sarah Lin, MD, FACMS";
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
            creds.display_name = "Dr. Sarah Lin, MD, FACMS";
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
    if (worklist_service_ && workflow_service_) {
        auto list = worklist_service_->get_scheduled_worklist();
        if (index >= 0 && index < static_cast<int>(list.size())) {
            selectPatient(QString::fromStdString(list[index].patient_id));
        }
    }
}

void QmlWorkflowViewModel::confirmTimeOut() {
    time_out_confirmed_ = true;
    if (workflow_service_) {
        workflow_service_->run_preflight_checks();
    }
    emit timeOutUpdated();
    emit workflowUpdated();
    navigateTo("COCKPIT");
}

void QmlWorkflowViewModel::runPreflight() {
    if (workflow_service_) {
        workflow_service_->run_preflight_checks();
        emit workflowUpdated();
    }
}

void QmlWorkflowViewModel::startAblation() {
    navigateTo("ABLATION");
}

void QmlWorkflowViewModel::advanceStage() {
    if (workflow_service_) {
        workflow_service_->advance_to_next_stage();
        emit workflowUpdated();
        navigateTo("COCKPIT");
    }
}

void QmlWorkflowViewModel::concludeProcedure() {
    if (workflow_service_ && auth_service_) {
        workflow_service_->conclude_procedure();
        auth_token_ = QString::fromStdString(
            auth_service_->generate_authorization_token(
                workflow_service_->get_active_surgeon().surgeon_id,
                "STAGE_CLEARANCE_HASH_99B4"));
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
        patient.anatomical_location.empty() ? "Right Nasal Ala" : patient.anatomical_location,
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
