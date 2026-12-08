#pragma once

#include <QObject>
#include <QString>
#include <QVariantList>
#include <QVariantMap>
#include "cockpit_types.hpp"
#include "cockpit_services.hpp"
#include "safety_interface.hpp"
#include <functional>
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
    Q_PROPERTY(QString indicationId READ indicationId NOTIFY indicationChanged)
    Q_PROPERTY(QString indicationTitle READ indicationTitle NOTIFY indicationChanged)
    Q_PROPERTY(QString indicationBadge READ indicationBadge NOTIFY indicationChanged)
    Q_PROPERTY(QString provisioningStatus READ provisioningStatus NOTIFY indicationChanged)
    Q_PROPERTY(bool isProvisioned READ isProvisioned NOTIFY indicationChanged)
    Q_PROPERTY(bool requireProvisioning READ requireProvisioning NOTIFY indicationChanged)
    Q_PROPERTY(bool biomedConnected READ biomedConnected NOTIFY indicationChanged)
    Q_PROPERTY(bool biomedGalvoPassed READ biomedGalvoPassed NOTIFY indicationChanged)
    Q_PROPERTY(bool biomedPowerPassed READ biomedPowerPassed NOTIFY indicationChanged)
    Q_PROPERTY(QString biomedStageLabel READ biomedStageLabel NOTIFY indicationChanged)
    Q_PROPERTY(bool isCommissioned READ isCommissioned NOTIFY indicationChanged)
    Q_PROPERTY(QString packetSha256 READ packetSha256 NOTIFY indicationChanged)
    Q_PROPERTY(QString handpieceSku READ handpieceSku NOTIFY indicationChanged)
    Q_PROPERTY(float maxPulseEnergyNj READ maxPulseEnergyNj NOTIFY indicationChanged)
    Q_PROPERTY(float stromalCushionUm READ stromalCushionUm NOTIFY indicationChanged)
    Q_PROPERTY(QString dicomBodyPart READ dicomBodyPart NOTIFY indicationChanged)
    Q_PROPERTY(QString snomedProcedure READ snomedProcedure NOTIFY indicationChanged)
    Q_PROPERTY(QVariantList commissioningStepLabels READ commissioningStepLabels NOTIFY indicationChanged)
    Q_PROPERTY(QString sensorModalityLabel READ sensorModalityLabel NOTIFY indicationChanged)
    Q_PROPERTY(QString actuatorPhyLabel READ actuatorPhyLabel NOTIFY indicationChanged)
    Q_PROPERTY(int profileRevision READ profileRevision NOTIFY indicationChanged)
    Q_PROPERTY(QString priorBiopsyAccession READ priorBiopsyAccession NOTIFY workflowUpdated)
    Q_PROPERTY(QString tzClassificationText READ tzClassificationText NOTIFY workflowUpdated)
    Q_PROPERTY(QString vetoReasonBadge READ vetoReasonBadge NOTIFY workflowUpdated)
    Q_PROPERTY(QString preOpVolumeSha256 READ preOpVolumeSha256 NOTIFY workflowUpdated)
    Q_PROPERTY(QString postOpVolumeSha256 READ postOpVolumeSha256 NOTIFY workflowUpdated)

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
    [[nodiscard]] QString indicationId() const;
    [[nodiscard]] QString indicationTitle() const;
    [[nodiscard]] QString indicationBadge() const;
    [[nodiscard]] QString provisioningStatus() const;
    [[nodiscard]] bool isProvisioned() const;
    [[nodiscard]] bool requireProvisioning() const;
    [[nodiscard]] bool biomedConnected() const;
    [[nodiscard]] bool biomedGalvoPassed() const;
    [[nodiscard]] bool biomedPowerPassed() const;
    [[nodiscard]] QString biomedStageLabel() const;
    [[nodiscard]] bool isCommissioned() const;
    [[nodiscard]] QString packetSha256() const;
    [[nodiscard]] QString handpieceSku() const;
    [[nodiscard]] float maxPulseEnergyNj() const;
    [[nodiscard]] float stromalCushionUm() const;
    [[nodiscard]] QString dicomBodyPart() const;
    [[nodiscard]] QString snomedProcedure() const;
    [[nodiscard]] QVariantList commissioningStepLabels() const;
    [[nodiscard]] QString sensorModalityLabel() const;
    [[nodiscard]] QString actuatorPhyLabel() const;
    [[nodiscard]] int profileRevision() const;
    [[nodiscard]] QString priorBiopsyAccession() const;
    [[nodiscard]] QString tzClassificationText() const;
    [[nodiscard]] QString vetoReasonBadge() const;
    [[nodiscard]] QString preOpVolumeSha256() const;
    [[nodiscard]] QString postOpVolumeSha256() const;

    void setRequireProvisioning(bool required);
    void setCommissionedState(bool commissioned, std::function<void()> on_commissioned_saved = nullptr);
    void setPacketMetadata(
        const QString& sha256,
        const QString& handpieceSku,
        float maxPulseNj,
        float stromalCushionUm,
        const QString& dicomBodyPart,
        const QString& snomedProcedure);
    void attachStateMachine(
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
        std::function<void()> on_safety_changed = nullptr);
    void updateBiomedProgress(
        bool connected,
        bool galvoPassed,
        bool powerPassed,
        const QString& stageLabel);

    void applyIndicationProfile(
        const QString& id,
        const QString& title,
        const QString& badge,
        const QString& status,
        bool transitionToInitComplete = false);

    void setOnProfileApplied(
        std::function<void(const QString& profileId, float safetyFloorUm, float watchdogTripUm)> callback);

    Q_INVOKABLE bool applyProvisionedProfileJson(const QString& json);
    Q_INVOKABLE bool selectDemoProfile(const QString& profileId);
    Q_INVOKABLE void bootProvisionedWorkstation();
    Q_INVOKABLE void completeFirstRunWizard();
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
    void indicationChanged();

private:
    std::shared_ptr<ISurgicalWorkflowService> workflow_service_;
    std::shared_ptr<IPatientWorklistService> worklist_service_;
    std::shared_ptr<ICryptographicAuthService> auth_service_;
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine_;
    std::function<void()> on_safety_changed_;

    QString current_screen_{"BOOT"};
    bool post_self_test_passed_{false};
    bool time_out_confirmed_{false};
    QString auth_token_{};
    QString pacs_export_status_{"Ready to export"};
    QString indication_id_{"sc_os_multimodal"};
    QString indication_title_{"SurgicalCore OS™ Multi-Modal Workstation"};
    QString indication_badge_{"SC-OS"};
    QString provisioning_status_{"RUO Multi-Modal Runtime • 8-Slot Sensor Mux + <2 µs FPGA SAF-01"};
    bool is_provisioned_{false};
    bool require_provisioning_{false};
    bool biomed_connected_{false};
    bool biomed_galvo_passed_{false};
    bool biomed_power_passed_{false};
    QString biomed_stage_label_{"AWAITING BIOMED CONNECTION..."};
    bool is_commissioned_{true};
    std::function<void()> on_commissioned_saved_;
    QString packet_sha256_{};
    QString handpiece_sku_{"SC-MUX-UNIVERSAL-V1"};
    float max_pulse_energy_nj_{2500.0f};
    float stromal_cushion_um_{150.0f};
    QString dicom_body_part_{"MULTIMODAL"};
    QString snomed_procedure_{"387713003"};
    QVariantList commissioning_step_labels_;
    QString sensor_modality_label_{"8-Slot Universal Sensor Multiplexer (64³ Zero-Copy)"};
    QString actuator_phy_label_{"6-Channel Multi-PHY FPGA Demux (<2 µs SAF-01 Gate)"};
    int profile_revision_{1};
    std::function<void(const QString& profileId, float safetyFloorUm, float watchdogTripUm)> on_profile_applied_;
};

} // namespace SurgicalCore::Cockpit
