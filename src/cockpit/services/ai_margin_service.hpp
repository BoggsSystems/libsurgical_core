#pragma once

#include "cockpit_services.hpp"
#include "streaming_ai_pipeline.hpp"
#include <mutex>
#include <memory>
#include <atomic>

namespace SurgicalCore::Cockpit {

class AIMarginService : public IAIMarginService {
public:
    explicit AIMarginService(float amber_threshold_um = 20.0f);
    ~AIMarginService() override;

    bool start_streaming() override;
    void stop_streaming() override;
    [[nodiscard]] bool is_streaming() const noexcept override;

    bool simulate_optical_sweep(uint32_t slice_count = 64) override;

    [[nodiscard]] AIMarginHUDState get_margin_hud_state() const override;

    void set_audio_alert_enabled(bool enabled) override;
    [[nodiscard]] bool is_audio_alert_enabled() const noexcept override;

private:
    float amber_threshold_um_{20.0f};
    std::unique_ptr<SurgicalCore::AI::StreamingAIPipeline> pipeline_;
    mutable std::mutex state_mutex_;
    AIMarginHUDState current_state_{};
    std::atomic<bool> is_streaming_{false};
    std::atomic<bool> audio_enabled_{true};
};

} // namespace SurgicalCore::Cockpit
