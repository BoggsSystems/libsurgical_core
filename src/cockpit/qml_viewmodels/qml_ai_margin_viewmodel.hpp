#pragma once

#include <QObject>
#include <QString>
#include "cockpit_types.hpp"
#include "cockpit_services.hpp"
#include <memory>

namespace SurgicalCore::Cockpit {

class QmlAIMarginViewModel : public QObject {
    Q_OBJECT

    Q_PROPERTY(float minimalClearanceUm READ minimalClearanceUm NOTIFY marginUpdated)
    Q_PROPERTY(QString closestClockPosition READ closestClockPosition NOTIFY marginUpdated)
    Q_PROPERTY(bool hasAmberAlert READ hasAmberAlert NOTIFY marginUpdated)
    Q_PROPERTY(QString alertSummary READ alertSummary NOTIFY marginUpdated)
    Q_PROPERTY(int meshVertexCount READ meshVertexCount NOTIFY marginUpdated)
    Q_PROPERTY(int meshTriangleCount READ meshTriangleCount NOTIFY marginUpdated)
    Q_PROPERTY(double aiLatencyMs READ aiLatencyMs NOTIFY marginUpdated)
    Q_PROPERTY(bool isStreamingActive READ isStreamingActive NOTIFY marginUpdated)
    Q_PROPERTY(bool audioAlertEnabled READ audioAlertEnabled NOTIFY audioAlertToggled)

public:
    explicit QmlAIMarginViewModel(std::shared_ptr<IAIMarginService> margin_service, QObject* parent = nullptr);
    ~QmlAIMarginViewModel() override = default;

    [[nodiscard]] float minimalClearanceUm() const;
    [[nodiscard]] QString closestClockPosition() const;
    [[nodiscard]] bool hasAmberAlert() const;
    [[nodiscard]] QString alertSummary() const;
    [[nodiscard]] int meshVertexCount() const;
    [[nodiscard]] int meshTriangleCount() const;
    [[nodiscard]] double aiLatencyMs() const;
    [[nodiscard]] bool isStreamingActive() const;
    [[nodiscard]] bool audioAlertEnabled() const;

    // Retrieve distance for a specific sector (1-12)
    Q_INVOKABLE float getSectorClearance(int sectorHour) const;
    // Check if sector has amber alert
    Q_INVOKABLE bool isSectorAmber(int sectorHour) const;

    // Trigger optical probe sweep simulation
    Q_INVOKABLE void triggerOpticalSweep(int sliceCount = 64);

    // Toggle audio alert cues
    Q_INVOKABLE void toggleAudioAlert();

    // Refresh state from underlying service
    void refresh();

signals:
    void marginUpdated();
    void audioAlertToggled();

private:
    std::shared_ptr<IAIMarginService> margin_service_;
    AIMarginHUDState cached_state_{};
};

} // namespace SurgicalCore::Cockpit
