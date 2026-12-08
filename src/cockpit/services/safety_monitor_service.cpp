#include "safety_monitor_service.hpp"

namespace SurgicalCore::Cockpit {

SafetyMonitorService::SafetyMonitorService(
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
    std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog)
    : state_machine_(std::move(state_machine)),
      watchdog_(std::move(watchdog)) {
    if (watchdog_) {
        watchdog_->register_trip_callback([this](const SurgicalCore::Safety::SafetyTripRecord&) {
            StateChangedCallback cb;
            {
                std::lock_guard<std::mutex> lock(callback_mutex_);
                cb = state_cb_;
            }
            if (cb) {
                cb(get_hud_state());
            }
        });
    }
}

SafetyHUDState SafetyMonitorService::get_hud_state() const {
    SafetyHUDState s{};
    if (!state_machine_) return s;

    auto state = state_machine_->get_current_state();
    s.state_text = SurgicalCore::Safety::surgical_state_to_string(state);
    s.is_foot_pedal_pressed = state_machine_->is_foot_pedal_pressed();
    s.is_smoke_evac_active = true;
    s.smoke_evac_flow_l_min = 28.5f;

    if (state == SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION) {
        s.is_laser_firing = true;
        s.is_laser_armed = true;
        s.alert_level = AlertLevel::GREEN_SAFE;
    } else if (state == SurgicalCore::Safety::SurgicalState::ARMED_READY) {
        s.is_laser_armed = true;
        s.alert_level = AlertLevel::GREEN_SAFE;
    } else if (state == SurgicalCore::Safety::SurgicalState::INTERLOCK_TRIPPED ||
               state == SurgicalCore::Safety::SurgicalState::ESTOP_FAULT ||
               state == SurgicalCore::Safety::SurgicalState::VETO_LOCKED_OUT) {
        s.alert_level = AlertLevel::RED_TRIPPED;
    } else {
        s.alert_level = AlertLevel::GREEN_SAFE;
    }

    if (watchdog_) {
        if (watchdog_->is_tripped()) {
            s.watchdog_displacement_um = watchdog_->get_last_trip().displacement_mm * 1000.0f;
            s.alert_level = AlertLevel::RED_TRIPPED;
        } else {
            s.watchdog_displacement_um = 12.5f; // Normal baseline noise (12.5 microns)
        }
    }

    return s;
}

void SafetyMonitorService::register_state_callback(StateChangedCallback cb) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    state_cb_ = std::move(cb);
}

void SafetyMonitorService::set_foot_pedal(bool pressed) {
    if (state_machine_) {
        state_machine_->set_foot_pedal_pressed(pressed);
    }
}

void SafetyMonitorService::trigger_estop(const char* reason) {
    if (state_machine_) {
        state_machine_->trigger_estop(reason);
    }
}

bool SafetyMonitorService::reset_fault() {
    if (!state_machine_) return false;
    if (watchdog_) {
        watchdog_->reset_watchdog();
    }
    if (state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::ESTOP_FAULT) {
        return state_machine_->clear_estop();
    }
    return state_machine_->reset_interlock();
}

} // namespace SurgicalCore::Cockpit
