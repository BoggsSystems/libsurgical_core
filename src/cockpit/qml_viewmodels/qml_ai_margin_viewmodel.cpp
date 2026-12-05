#include "qml_ai_margin_viewmodel.hpp"

namespace SurgicalCore::Cockpit {

QmlAIMarginViewModel::QmlAIMarginViewModel(
    std::shared_ptr<IAIMarginService> margin_service, QObject* parent)
    : QObject(parent), margin_service_(std::move(margin_service)) {
    refresh();
}

float QmlAIMarginViewModel::minimalClearanceUm() const {
    return cached_state_.minimal_clearance_um;
}

QString QmlAIMarginViewModel::closestClockPosition() const {
    return QString::fromStdString(cached_state_.closest_clock_position);
}

bool QmlAIMarginViewModel::hasAmberAlert() const {
    return cached_state_.has_amber_alert;
}

QString QmlAIMarginViewModel::alertSummary() const {
    return QString::fromStdString(cached_state_.last_alert_summary);
}

int QmlAIMarginViewModel::meshVertexCount() const {
    return static_cast<int>(cached_state_.mesh_vertex_count);
}

int QmlAIMarginViewModel::meshTriangleCount() const {
    return static_cast<int>(cached_state_.mesh_triangle_count);
}

double QmlAIMarginViewModel::aiLatencyMs() const {
    return cached_state_.ai_inference_latency_ms;
}

bool QmlAIMarginViewModel::isStreamingActive() const {
    return cached_state_.is_streaming_active;
}

bool QmlAIMarginViewModel::audioAlertEnabled() const {
    return cached_state_.audio_alert_enabled;
}

float QmlAIMarginViewModel::getSectorClearance(int sectorHour) const {
    if (sectorHour >= 1 && sectorHour <= 12) {
        return cached_state_.sector_clearance_um[sectorHour - 1];
    }
    return 50.0f;
}

bool QmlAIMarginViewModel::isSectorAmber(int sectorHour) const {
    if (sectorHour >= 1 && sectorHour <= 12) {
        int idx = sectorHour - 1;
        return cached_state_.sector_amber_warning[idx] || (cached_state_.sector_clearance_um[idx] <= 20.0f);
    }
    return false;
}

void QmlAIMarginViewModel::triggerOpticalSweep(int sliceCount) {
    if (margin_service_) {
        margin_service_->simulate_optical_sweep(static_cast<uint32_t>(sliceCount));
        refresh();
    }
}

void QmlAIMarginViewModel::toggleAudioAlert() {
    if (margin_service_) {
        bool curr = margin_service_->is_audio_alert_enabled();
        margin_service_->set_audio_alert_enabled(!curr);
        refresh();
        emit audioAlertToggled();
    }
}

void QmlAIMarginViewModel::refresh() {
    if (margin_service_) {
        cached_state_ = margin_service_->get_margin_hud_state();
        emit marginUpdated();
    }
}

} // namespace SurgicalCore::Cockpit
