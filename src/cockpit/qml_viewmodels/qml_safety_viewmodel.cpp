#include "qml_safety_viewmodel.hpp"

namespace SurgicalCore::Cockpit {

QmlSafetyViewModel::QmlSafetyViewModel(
    std::shared_ptr<ISafetyMonitorService> safety_service, QObject* parent)
    : QObject(parent), safety_service_(std::move(safety_service)) {}

QString QmlSafetyViewModel::stateText() const {
    if (motion_tripped_) {
        return QStringLiteral("ESTOP_TRIGGERED");
    }
    if (safety_service_) {
        return QString::fromStdString(safety_service_->get_hud_state().state_text);
    }
    return QStringLiteral("STANDBY");
}

QString QmlSafetyViewModel::alertLevel() const {
    if (motion_tripped_) {
        return QStringLiteral("RED_TRIPPED");
    }
    if (safety_service_) {
        auto lvl = safety_service_->get_hud_state().alert_level;
        if (lvl == AlertLevel::GREEN_SAFE) return QStringLiteral("GREEN_SAFE");
        if (lvl == AlertLevel::YELLOW_WARNING) return QStringLiteral("YELLOW_WARNING");
        return QStringLiteral("RED_TRIPPED");
    }
    return QStringLiteral("GREEN_SAFE");
}

float QmlSafetyViewModel::displacementUm() const {
    if (motion_tripped_) {
        return simulated_displacement_;
    }
    return safety_service_ ? safety_service_->get_hud_state().watchdog_displacement_um : 12.5f;
}

bool QmlSafetyViewModel::isFootPedalPressed() const {
    return safety_service_ ? safety_service_->get_hud_state().is_foot_pedal_pressed : false;
}

float QmlSafetyViewModel::smokeFlowRate() const {
    return safety_service_ ? safety_service_->get_hud_state().smoke_evac_flow_l_min : 28.5f;
}

bool QmlSafetyViewModel::isLaserArmed() const {
    if (motion_tripped_) return false;
    return is_armed_ || (safety_service_ && safety_service_->get_hud_state().is_laser_armed);
}

bool QmlSafetyViewModel::isLaserFiring() const {
    if (motion_tripped_) return false;
    return is_ablating_ && isFootPedalPressed();
}

float QmlSafetyViewModel::ablationProgress() const {
    return ablation_progress_;
}

float QmlSafetyViewModel::craterDepthMm() const {
    return crater_depth_mm_;
}

bool QmlSafetyViewModel::isAblating() const {
    return is_ablating_;
}

bool QmlSafetyViewModel::isMotionTripped() const {
    return motion_tripped_;
}

void QmlSafetyViewModel::triggerEstop(const QString& reason) {
    motion_tripped_ = true;
    is_ablating_ = false;
    is_armed_ = false;
    if (safety_service_) {
        safety_service_->trigger_estop(reason.toStdString().c_str());
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::resetFault() {
    motion_tripped_ = false;
    simulated_displacement_ = 12.5f;
    if (safety_service_) {
        safety_service_->reset_fault();
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::setFootPedal(bool pressed) {
    if (safety_service_) {
        safety_service_->set_foot_pedal(pressed);
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::armLaser(bool armed) {
    if (!motion_tripped_) {
        is_armed_ = armed;
        emit safetyUpdated();
    }
}

void QmlSafetyViewModel::startSimulatedAblation() {
    if (!motion_tripped_) {
        is_armed_ = true;
        is_ablating_ = true;
        emit safetyUpdated();
        emit ablationUpdated();
    }
}

void QmlSafetyViewModel::stopSimulatedAblation() {
    is_ablating_ = false;
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::advanceAblationTick() {
    if (is_ablating_ && isFootPedalPressed() && !motion_tripped_) {
        ablation_progress_ += 2.5f;
        if (ablation_progress_ > 100.0f) {
            ablation_progress_ = 100.0f;
            is_ablating_ = false;
        }
        crater_depth_mm_ = (ablation_progress_ / 100.0f) * 0.85f;
        emit ablationUpdated();
        emit safetyUpdated();
    }
}

void QmlSafetyViewModel::injectPatientMotion(float displacementUm) {
    simulated_displacement_ = displacementUm;
    motion_tripped_ = true;
    is_ablating_ = false;
    is_armed_ = false;
    if (safety_service_) {
        safety_service_->trigger_estop("HIL_MOTION_DISPLACEMENT_EXCEEDED_50UM");
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

} // namespace SurgicalCore::Cockpit
