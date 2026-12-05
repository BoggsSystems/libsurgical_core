#pragma once

#include <QObject>
#include <QString>
#include "cockpit_types.hpp"
#include "cockpit_services.hpp"
#include <memory>

namespace SurgicalCore::Cockpit {

class QmlSafetyViewModel : public QObject {
    Q_OBJECT

    Q_PROPERTY(QString stateText READ stateText NOTIFY safetyUpdated)
    Q_PROPERTY(QString alertLevel READ alertLevel NOTIFY safetyUpdated)
    Q_PROPERTY(float displacementUm READ displacementUm NOTIFY safetyUpdated)
    Q_PROPERTY(bool isFootPedalPressed READ isFootPedalPressed NOTIFY safetyUpdated)
    Q_PROPERTY(float smokeFlowRate READ smokeFlowRate NOTIFY safetyUpdated)
    Q_PROPERTY(bool isLaserArmed READ isLaserArmed NOTIFY safetyUpdated)
    Q_PROPERTY(bool isLaserFiring READ isLaserFiring NOTIFY safetyUpdated)
    Q_PROPERTY(float ablationProgress READ ablationProgress NOTIFY ablationUpdated)
    Q_PROPERTY(float craterDepthMm READ craterDepthMm NOTIFY ablationUpdated)
    Q_PROPERTY(bool isAblating READ isAblating NOTIFY ablationUpdated)
    Q_PROPERTY(bool isMotionTripped READ isMotionTripped NOTIFY safetyUpdated)

public:
    explicit QmlSafetyViewModel(std::shared_ptr<ISafetyMonitorService> safety_service, QObject* parent = nullptr);
    ~QmlSafetyViewModel() override = default;

    [[nodiscard]] QString stateText() const;
    [[nodiscard]] QString alertLevel() const;
    [[nodiscard]] float displacementUm() const;
    [[nodiscard]] bool isFootPedalPressed() const;
    [[nodiscard]] float smokeFlowRate() const;
    [[nodiscard]] bool isLaserArmed() const;
    [[nodiscard]] bool isLaserFiring() const;
    [[nodiscard]] float ablationProgress() const;
    [[nodiscard]] float craterDepthMm() const;
    [[nodiscard]] bool isAblating() const;
    [[nodiscard]] bool isMotionTripped() const;

    Q_INVOKABLE void triggerEstop(const QString& reason = "GUI_TOUCH_ESTOP");
    Q_INVOKABLE void resetFault();
    Q_INVOKABLE void setFootPedal(bool pressed);
    Q_INVOKABLE void armLaser(bool armed);
    Q_INVOKABLE void startSimulatedAblation();
    Q_INVOKABLE void stopSimulatedAblation();
    Q_INVOKABLE void advanceAblationTick();
    Q_INVOKABLE void injectPatientMotion(float displacementUm = 250.0f);

signals:
    void safetyUpdated();
    void ablationUpdated();

private:
    std::shared_ptr<ISafetyMonitorService> safety_service_;
    float ablation_progress_{0.0f};
    float crater_depth_mm_{0.0f};
    bool is_ablating_{false};
    bool is_armed_{false};
    bool motion_tripped_{false};
    float simulated_displacement_{12.5f};
};

} // namespace SurgicalCore::Cockpit
