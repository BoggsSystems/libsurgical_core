#pragma once

#include <QObject>
#include <QString>
#include <QVariantList>
#include <QVariantMap>
#include "cockpit_types.hpp"
#include "cockpit_services.hpp"
#include <memory>

namespace SurgicalCore::Cockpit {

class QmlWorkflowViewModel : public QObject {
    Q_OBJECT

    Q_PROPERTY(QString currentScreen READ currentScreen NOTIFY screenChanged)
    Q_PROPERTY(bool postSelfTestPassed READ postSelfTestPassed NOTIFY postTestUpdated)
    Q_PROPERTY(bool isTimeOutConfirmed READ isTimeOutConfirmed NOTIFY timeOutUpdated)
    Q_PROPERTY(QString surgeonName READ surgeonName NOTIFY workflowUpdated)
    Q_PROPERTY(QString surgeonRole READ surgeonRole NOTIFY workflowUpdated)
    Q_PROPERTY(QString patientName READ patientName NOTIFY workflowUpdated)
    Q_PROPERTY(QString patientMRN READ patientMRN NOTIFY workflowUpdated)
    Q_PROPERTY(QString anatomicalLocation READ anatomicalLocation NOTIFY workflowUpdated)
    Q_PROPERTY(QString presumptiveDiagnosis READ presumptiveDiagnosis NOTIFY workflowUpdated)
    Q_PROPERTY(int currentStage READ currentStage NOTIFY workflowUpdated)
    Q_PROPERTY(float marginClearancePercent READ marginClearancePercent NOTIFY workflowUpdated)
    Q_PROPERTY(float residualTumorVolume READ residualTumorVolume NOTIFY workflowUpdated)
    Q_PROPERTY(bool isMarginNegative READ isMarginNegative NOTIFY workflowUpdated)
    Q_PROPERTY(QVariantList availableSurgeons READ availableSurgeons CONSTANT)
    Q_PROPERTY(QVariantList patientWorklist READ patientWorklist NOTIFY worklistUpdated)
    Q_PROPERTY(QString authorizationToken READ authorizationToken NOTIFY workflowUpdated)
    Q_PROPERTY(QString pacsExportStatus READ pacsExportStatus NOTIFY pacsExportStatusChanged)

public:
    explicit QmlWorkflowViewModel(
        std::shared_ptr<ISurgicalWorkflowService> workflow_service,
        std::shared_ptr<IPatientWorklistService> worklist_service,
        std::shared_ptr<ICryptographicAuthService> auth_service,
        QObject* parent = nullptr);
    ~QmlWorkflowViewModel() override = default;

    [[nodiscard]] QString currentScreen() const;
    [[nodiscard]] bool postSelfTestPassed() const;
    [[nodiscard]] bool isTimeOutConfirmed() const;
    [[nodiscard]] QString surgeonName() const;
    [[nodiscard]] QString surgeonRole() const;
    [[nodiscard]] QString patientName() const;
    [[nodiscard]] QString patientMRN() const;
    [[nodiscard]] QString anatomicalLocation() const;
    [[nodiscard]] QString presumptiveDiagnosis() const;
    [[nodiscard]] int currentStage() const;
    [[nodiscard]] float marginClearancePercent() const;
    [[nodiscard]] float residualTumorVolume() const;
    [[nodiscard]] bool isMarginNegative() const;
    [[nodiscard]] QVariantList availableSurgeons() const;
    [[nodiscard]] QVariantList patientWorklist() const;
    [[nodiscard]] QString authorizationToken() const;
    [[nodiscard]] QString pacsExportStatus() const;

    Q_INVOKABLE void navigateTo(const QString& screen);
    Q_INVOKABLE void runHardwareSelfTest();
    Q_INVOKABLE void badgeIn(const QString& badgeId = "RFID_TAG_98721A");
    Q_INVOKABLE void badgeInWithPin(const QString& pin = "1234");
    Q_INVOKABLE void selectPatient(const QString& mrn = "MRN_839201");
    Q_INVOKABLE void selectPatientByIndex(int index);
    Q_INVOKABLE void confirmTimeOut();
    Q_INVOKABLE void runPreflight();
    Q_INVOKABLE void startAblation();
    Q_INVOKABLE void advanceStage();
    Q_INVOKABLE void concludeProcedure();
    Q_INVOKABLE bool exportToHospitalPACS();
    Q_INVOKABLE void logout();

signals:
    void screenChanged();
    void postTestUpdated();
    void timeOutUpdated();
    void worklistUpdated();
    void workflowUpdated();
    void pacsExportStatusChanged();

private:
    std::shared_ptr<ISurgicalWorkflowService> workflow_service_;
    std::shared_ptr<IPatientWorklistService> worklist_service_;
    std::shared_ptr<ICryptographicAuthService> auth_service_;

    QString current_screen_{"BOOT"};
    bool post_self_test_passed_{false};
    bool time_out_confirmed_{false};
    QString auth_token_{};
    QString pacs_export_status_{"Ready to export"};
};

} // namespace SurgicalCore::Cockpit
