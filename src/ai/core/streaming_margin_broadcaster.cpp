#include "streaming_margin_broadcaster.hpp"
#include <chrono>
#include <algorithm>

namespace SurgicalCore::AI {

StreamingMarginBroadcaster::StreamingMarginBroadcaster(float amber_alert_threshold_um)
    : alert_threshold_um_(amber_alert_threshold_um) {}

void StreamingMarginBroadcaster::register_listener(MarginAlertCallback callback) {
    if (callback) {
        std::lock_guard<std::mutex> lock(mutex_);
        listeners_.push_back(std::move(callback));
    }
}

void StreamingMarginBroadcaster::clear_listeners() {
    std::lock_guard<std::mutex> lock(mutex_);
    listeners_.clear();
}

void StreamingMarginBroadcaster::broadcast_report(const MarginClearanceReport& report, uint64_t source_timestamp_ns) {
    std::vector<AmberAlertEvent> current_alerts;
    std::vector<MarginAlertCallback> active_listeners;

    auto now_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());

    {
        std::lock_guard<std::mutex> lock(mutex_);
        total_reports_++;
        last_min_clearance_ = report.overall_min_clearance_um;
        if (report.overall_min_clearance_um < min_clearance_recorded_) {
            min_clearance_recorded_ = report.overall_min_clearance_um;
        }

        // Check 12-sector clearances for breaches below threshold
        for (uint32_t i = 0; i < 12; ++i) {
            float clearance = report.sector_clearance_um[i];
            if (clearance <= alert_threshold_um_ || report.sector_amber_warning[i]) {
                AmberAlertEvent alert{};
                alert.timestamp_ns = now_ns;
                alert.sector_index = i + 1; // 1 to 12
                alert.clock_position = std::to_string(i + 1) + ":00";
                alert.clearance_um = clearance;
                alert.is_deep_margin = (i == 5); // 6:00 (inferior / deep bed)

                current_alerts.push_back(alert);
                alert_history_.push_back(alert);
                total_alerts_++;
            }
        }

        has_active_alert_ = !current_alerts.empty();

        if (source_timestamp_ns > 0 && now_ns > source_timestamp_ns) {
            double latency_ms = static_cast<double>(now_ns - source_timestamp_ns) / 1e6;
            sum_latencies_ms_ += latency_ms;
            latency_samples_++;
        }

        active_listeners = listeners_;
    }

    // Invoke listeners outside lock to prevent inversion/deadlocks
    for (const auto& listener : active_listeners) {
        if (listener) {
            listener(report, current_alerts);
        }
    }
}

StreamingMarginTelemetry StreamingMarginBroadcaster::get_telemetry() const {
    std::lock_guard<std::mutex> lock(mutex_);
    StreamingMarginTelemetry t{};
    t.total_reports_emitted = total_reports_;
    t.total_amber_alerts_triggered = total_alerts_;
    t.min_clearance_recorded_um = min_clearance_recorded_;
    t.last_min_clearance_um = last_min_clearance_;
    t.has_active_alert = has_active_alert_;
    if (latency_samples_ > 0) {
        t.mean_emission_latency_ms = sum_latencies_ms_ / static_cast<double>(latency_samples_);
    }
    return t;
}

std::vector<AmberAlertEvent> StreamingMarginBroadcaster::get_recent_alerts(size_t max_alerts) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (alert_history_.empty() || max_alerts == 0) {
        return {};
    }
    size_t count = std::min(max_alerts, alert_history_.size());
    return std::vector<AmberAlertEvent>(alert_history_.end() - count, alert_history_.end());
}

} // namespace SurgicalCore::AI
