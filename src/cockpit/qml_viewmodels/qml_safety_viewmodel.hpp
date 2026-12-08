#pragma once

#include <QObject>
#include <QString>
#include "cockpit_types.hpp"
#include "cockpit_services.hpp"
#include "fpga_bus_interface.hpp"
#include "safety_interface.hpp"
#include <memory>

namespace SurgicalCore::Cockpit {

class QmlSafetyViewModel : public QObject {
    Q_OBJECT

    Q_PROPERTY(QString stateText READ stateText NOTIFY safetyUpdated)
    Q_PROPERTY(QString aomStateText READ aomStateText NOTIFY safetyUpdated)
    Q_PROPERTY(QString shutterStateText READ shutterStateText NOTIFY safetyUpdated)
    Q_PROPERTY(QString alertLevel READ alertLevel NOTIFY safetyUpdated)
    Q_PROPERTY(QString skirtSealSummary READ skirtSealSummary NOTIFY safetyUpdated)
    Q_PROPERTY(int sealedSkirtQuadrants READ sealedSkirtQuadrants NOTIFY safetyUpdated)
    Q_PROPERTY(float dryGasPurgeLMin READ dryGasPurgeLMin NOTIFY safetyUpdated)
    Q_PROPERTY(QString ablationGearText READ ablationGearText NOTIFY ablationUpdated)
    Q_PROPERTY(bool isFeatheringGear READ isFeatheringGear NOTIFY ablationUpdated)
    Q_PROPERTY(float remainingChairMinutes READ remainingChairMinutes NOTIFY ablationUpdated)
    Q_PROPERTY(bool aimingReticleActive READ aimingReticleActive NOTIFY safetyUpdated)
    Q_PROPERTY(QString aimingReticleCoordText READ aimingReticleCoordText NOTIFY safetyUpdated)
    Q_PROPERTY(int activeTileIndex READ activeTileIndex NOTIFY ablationUpdated)
    Q_PROPERTY(int totalMosaicTiles READ totalMosaicTiles CONSTANT)
    Q_PROPERTY(float seamRmseUm READ seamRmseUm CONSTANT)
    Q_PROPERTY(bool isPlumeFlushActive READ isPlumeFlushActive NOTIFY ablationUpdated)
    Q_PROPERTY(bool isSafeToUndock READ isSafeToUndock NOTIFY safetyUpdated)
    Q_PROPERTY(float plumeFlushSecondsLeft READ plumeFlushSecondsLeft NOTIFY ablationUpdated)
    Q_PROPERTY(float plumeTurnovers READ plumeTurnovers NOTIFY ablationUpdated)
    Q_PROPERTY(float displacementUm READ displacementUm NOTIFY safetyUpdated)
    Q_PROPERTY(float rawPatientMotionUm READ rawPatientMotionUm NOTIFY safetyUpdated)
    Q_PROPERTY(float galvoCompensationUm READ galvoCompensationUm NOTIFY safetyUpdated)
    Q_PROPERTY(float activeCaptureWindowUm READ activeCaptureWindowUm NOTIFY safetyUpdated)
    Q_PROPERTY(bool isActiveStabilizationEnabled READ isActiveStabilizationEnabled NOTIFY safetyUpdated)
    Q_PROPERTY(float dockingVacuumMmHg READ dockingVacuumMmHg NOTIFY safetyUpdated)
    Q_PROPERTY(bool isDockingSealed READ isDockingSealed NOTIFY safetyUpdated)
    Q_PROPERTY(float watchdogLimitUm READ watchdogLimitUm NOTIFY safetyUpdated)
    Q_PROPERTY(bool fpgaMagicVerified READ fpgaMagicVerified NOTIFY safetyUpdated)
    Q_PROPERTY(QString fpgaMagicString READ fpgaMagicString NOTIFY safetyUpdated)
    Q_PROPERTY(QString firmwareVersionString READ firmwareVersionString NOTIFY safetyUpdated)
    Q_PROPERTY(bool estopClosedOk READ estopClosedOk NOTIFY safetyUpdated)
    Q_PROPERTY(int galvoFifoDepth READ galvoFifoDepth NOTIFY safetyUpdated)
    Q_PROPERTY(bool isFootPedalPressed READ isFootPedalPressed NOTIFY safetyUpdated)
    Q_PROPERTY(float smokeFlowRate READ smokeFlowRate NOTIFY safetyUpdated)
    Q_PROPERTY(bool isLaserArmed READ isLaserArmed NOTIFY safetyUpdated)
    Q_PROPERTY(bool isLaserFiring READ isLaserFiring NOTIFY safetyUpdated)
    Q_PROPERTY(bool isVetoLocked READ isVetoLocked NOTIFY safetyUpdated)
    Q_PROPERTY(float ablationProgress READ ablationProgress NOTIFY ablationUpdated)
    Q_PROPERTY(float craterDepthMm READ craterDepthMm NOTIFY ablationUpdated)
    Q_PROPERTY(bool isAblating READ isAblating NOTIFY ablationUpdated)
    Q_PROPERTY(bool isMotionTripped READ isMotionTripped NOTIFY safetyUpdated)
    Q_PROPERTY(bool isWatchdogZeroed READ isWatchdogZeroed NOTIFY safetyUpdated)
    Q_PROPERTY(float watchdogBaselineZMm READ watchdogBaselineZMm NOTIFY safetyUpdated)
    Q_PROPERTY(float watchdogRmsJitterUm READ watchdogRmsJitterUm NOTIFY safetyUpdated)
    Q_PROPERTY(int watchdogZeroProgress READ watchdogZeroProgress NOTIFY safetyUpdated)
    Q_PROPERTY(float smokeFlowFloorLMin READ smokeFlowFloorLMin CONSTANT)
    Q_PROPERTY(bool isSmokeEvacVerified READ isSmokeEvacVerified NOTIFY safetyUpdated)
    Q_PROPERTY(int smokeVerifyProgress READ smokeVerifyProgress NOTIFY safetyUpdated)
    Q_PROPERTY(int faultClkDelta READ faultClkDelta NOTIFY safetyUpdated)
    Q_PROPERTY(float faultCutoffLatencyUs READ faultCutoffLatencyUs NOTIFY safetyUpdated)
    Q_PROPERTY(QString latchedFaultCauseText READ latchedFaultCauseText NOTIFY safetyUpdated)
    Q_PROPERTY(int minSdfUm READ minSdfUm NOTIFY safetyUpdated)
    Q_PROPERTY(int safetyFloorUm READ safetyFloorUm NOTIFY safetyUpdated)
    Q_PROPERTY(bool isFpgaFaultLatched READ isFpgaFaultLatched NOTIFY safetyUpdated)

public:
    explicit QmlSafetyViewModel(std::shared_ptr<ISafetyMonitorService> safety_service, QObject* parent = nullptr);
    ~QmlSafetyViewModel() override = default;

    void attachHardware(
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus,
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
        std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog);

    [[nodiscard]] QString stateText() const;
    [[nodiscard]] QString aomStateText() const;
    [[nodiscard]] QString shutterStateText() const;
    [[nodiscard]] QString alertLevel() const;
    [[nodiscard]] QString skirtSealSummary() const;
    [[nodiscard]] int sealedSkirtQuadrants() const;
    [[nodiscard]] float dryGasPurgeLMin() const;
    [[nodiscard]] QString ablationGearText() const;
    [[nodiscard]] bool isFeatheringGear() const;
    [[nodiscard]] float remainingChairMinutes() const;
    [[nodiscard]] bool aimingReticleActive() const;
    [[nodiscard]] QString aimingReticleCoordText() const;
    [[nodiscard]] int activeTileIndex() const;
    [[nodiscard]] int totalMosaicTiles() const { return 16; }
    [[nodiscard]] float seamRmseUm() const { return 1.25f; }
    [[nodiscard]] bool isPlumeFlushActive() const;
    [[nodiscard]] bool isSafeToUndock() const;
    [[nodiscard]] float plumeFlushSecondsLeft() const;
    [[nodiscard]] float plumeTurnovers() const;
    [[nodiscard]] float displacementUm() const;
    [[nodiscard]] float rawPatientMotionUm() const;
    [[nodiscard]] float galvoCompensationUm() const;
    [[nodiscard]] float activeCaptureWindowUm() const;
    [[nodiscard]] bool isActiveStabilizationEnabled() const;
    [[nodiscard]] float dockingVacuumMmHg() const;
    [[nodiscard]] bool isDockingSealed() const;
    [[nodiscard]] float watchdogLimitUm() const;
    [[nodiscard]] bool fpgaMagicVerified() const;
    [[nodiscard]] QString fpgaMagicString() const;
    [[nodiscard]] QString firmwareVersionString() const;
    [[nodiscard]] bool estopClosedOk() const;
    [[nodiscard]] int galvoFifoDepth() const;
    [[nodiscard]] bool isFootPedalPressed() const;
    [[nodiscard]] float smokeFlowRate() const;
    [[nodiscard]] bool isLaserArmed() const;
    [[nodiscard]] bool isLaserFiring() const;
    [[nodiscard]] bool isVetoLocked() const;
    [[nodiscard]] float ablationProgress() const;
    [[nodiscard]] float craterDepthMm() const;
    [[nodiscard]] bool isAblating() const;
    [[nodiscard]] bool isMotionTripped() const;
    [[nodiscard]] bool isWatchdogZeroed() const;
    [[nodiscard]] float watchdogBaselineZMm() const;
    [[nodiscard]] float watchdogRmsJitterUm() const;
    [[nodiscard]] int watchdogZeroProgress() const;
    [[nodiscard]] float smokeFlowFloorLMin() const { return 25.0f; }
    [[nodiscard]] bool isSmokeEvacVerified() const;
    [[nodiscard]] int smokeVerifyProgress() const;
    [[nodiscard]] int faultClkDelta() const;
    [[nodiscard]] float faultCutoffLatencyUs() const;
    [[nodiscard]] QString latchedFaultCauseText() const;
    [[nodiscard]] int minSdfUm() const;
    [[nodiscard]] int safetyFloorUm() const;
    [[nodiscard]] bool isFpgaFaultLatched() const;

    Q_INVOKABLE bool injectDemoFault(const QString& faultType);
    Q_INVOKABLE bool runHardwarePost();
    Q_INVOKABLE void notifySafetyStateChanged();
    Q_INVOKABLE void triggerEstop(const QString& reason = "GUI_TOUCH_ESTOP");
    Q_INVOKABLE void resetFault();
    Q_INVOKABLE void setFootPedal(bool pressed);
    Q_INVOKABLE void armLaser(bool armed);
    Q_INVOKABLE void startSimulatedAblation();
    Q_INVOKABLE void stopSimulatedAblation();
    Q_INVOKABLE void advanceAblationTick();
    Q_INVOKABLE void injectPatientMotion(float displacementUm = 250.0f);
    Q_INVOKABLE void simulatePhysiologicalBreathPulse(float peakUm = 75.0f);
    Q_INVOKABLE void simulateSingleQuadrantCleft(bool cleftActive);
    Q_INVOKABLE void toggleAimingReticle();
    Q_INVOKABLE bool stepPostAblationPlumeFlush();
    Q_INVOKABLE void beginWatchdogAutoZero();
    Q_INVOKABLE bool stepWatchdogAutoZero();
    Q_INVOKABLE void beginSmokeEvacCheck();
    Q_INVOKABLE bool stepSmokeEvacCheck();

signals:
    void safetyUpdated();
    void ablationUpdated();

private:
    std::shared_ptr<ISafetyMonitorService> safety_service_;
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus_;
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine_;
    std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog_;

    float ablation_progress_{0.0f};
    float crater_depth_mm_{0.0f};
    float last_evaluated_displacement_um_{0.0f};
    bool has_evaluated_pose_{false};
    uint64_t pose_seq_{10};
    uint64_t last_pose_ts_ns_{1'000'000ULL};
    float phys_time_s_{0.0f};
    float docking_vacuum_mmhg_{25.4f};
    bool single_cleft_active_{false};
    bool is_plume_flush_active_{false};
    float plume_flush_elapsed_s_{0.0f};
    bool is_watchdog_zeroed_{false};
    float watchdog_rms_jitter_um_{0.0f};
    float watchdog_zero_sum_sq_um2_{0.0f};
    int watchdog_zero_samples_{0};
    int watchdog_zero_progress_{0};
    bool is_smoke_evac_verified_{false};
    int smoke_verify_progress_{0};
};

} // namespace SurgicalCore::Cockpit
