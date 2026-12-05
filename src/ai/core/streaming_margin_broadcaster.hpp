#pragma once

#include "segmentation_types.hpp"
#include <vector>
#include <functional>
#include <mutex>
#include <chrono>
#include <string>

namespace SurgicalCore::AI {

struct AmberAlertEvent {
    uint64_t timestamp_ns{0};
    uint32_t sector_index{0};
    std::string clock_position;
    float clearance_um{0.0f};
    bool is_deep_margin{false};
};

struct StreamingMarginTelemetry {
    uint64_t total_reports_emitted{0};
    uint64_t total_amber_alerts_triggered{0};
    float min_clearance_recorded_um{9999.0f};
    double mean_emission_latency_ms{0.0};
    float last_min_clearance_um{0.0f};
    bool has_active_alert{false};
};

using MarginAlertCallback = std::function<void(const MarginClearanceReport&, const std::vector<AmberAlertEvent>&)>;

class StreamingMarginBroadcaster {
public:
    explicit StreamingMarginBroadcaster(float amber_alert_threshold_um = 20.0f);
    ~StreamingMarginBroadcaster() = default;

    // Register callback for margin reports
    void register_listener(MarginAlertCallback callback);

    // Clear all registered listeners
    void clear_listeners();

    // Broadcast a new report computed from the active 3D patch
    void broadcast_report(const MarginClearanceReport& report, uint64_t source_timestamp_ns = 0);

    // Configure alert distance threshold
    void set_alert_threshold(float threshold_um) noexcept { alert_threshold_um_ = threshold_um; }
    [[nodiscard]] float alert_threshold() const noexcept { return alert_threshold_um_; }

    [[nodiscard]] StreamingMarginTelemetry get_telemetry() const;
    [[nodiscard]] std::vector<AmberAlertEvent> get_recent_alerts(size_t max_alerts = 10) const;

private:
    float alert_threshold_um_{20.0f};

    mutable std::mutex mutex_;
    std::vector<MarginAlertCallback> listeners_;
    std::vector<AmberAlertEvent> alert_history_;

    uint64_t total_reports_{0};
    uint64_t total_alerts_{0};
    float min_clearance_recorded_{9999.0f};
    float last_min_clearance_{0.0f};
    bool has_active_alert_{false};

    double sum_latencies_ms_{0.0};
    uint64_t latency_samples_{0};
};

} // namespace SurgicalCore::AI
