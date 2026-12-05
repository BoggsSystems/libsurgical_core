#pragma once

#include "cockpit_services.hpp"
#include "safety_interface.hpp"
#include <mutex>
#include <memory>

namespace SurgicalCore::Cockpit {

class SafetyMonitorService : public ISafetyMonitorService {
public:
    explicit SafetyMonitorService(
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
        std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog);
    ~SafetyMonitorService() override = default;

    [[nodiscard]] SafetyHUDState get_hud_state() const override;

    void register_state_callback(StateChangedCallback cb) override;

    void set_foot_pedal(bool pressed) override;

    void trigger_estop(const char* reason) override;
    bool reset_fault() override;

private:
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine_;
    std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog_;

    mutable std::mutex callback_mutex_;
    StateChangedCallback state_cb_{nullptr};
};

} // namespace SurgicalCore::Cockpit
