#include "qml_safety_viewmodel.hpp"
#include "actuator_driver_interface.hpp"
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace SurgicalCore::Cockpit {

QmlSafetyViewModel::QmlSafetyViewModel(
    std::shared_ptr<ISafetyMonitorService> safety_service, QObject* parent)
    : QObject(parent), safety_service_(std::move(safety_service)) {}

void QmlSafetyViewModel::attachHardware(
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus,
    std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
    std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog) {
    fpga_bus_ = std::move(fpga_bus);
    state_machine_ = std::move(state_machine);
    watchdog_ = std::move(watchdog);
    emit safetyUpdated();
}

QString QmlSafetyViewModel::stateText() const {
    if (state_machine_) {
        return QString::fromStdString(
            SurgicalCore::Safety::surgical_state_to_string(state_machine_->get_current_state()));
    }
    if (safety_service_) {
        return QString::fromStdString(safety_service_->get_hud_state().state_text);
    }
    return QStringLiteral("STANDBY");
}

QString QmlSafetyViewModel::aomStateText() const {
    if (fpga_bus_) {
        const uint32_t raw = fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_AOM_RF_STATE);
        switch (static_cast<SurgicalCore::HAL::AomGateState>(raw)) {
            case SurgicalCore::HAL::AomGateState::BLANKED_SAFE: return QStringLiteral("BLANKED (<1µs)");
            case SurgicalCore::HAL::AomGateState::ARMED_GATED: return QStringLiteral("ARMED_GATED");
            case SurgicalCore::HAL::AomGateState::ACTIVE_PULSING: return QStringLiteral("PULSING");
            default: break;
        }
    }
    return QStringLiteral("BLANKED (<1µs)");
}

QString QmlSafetyViewModel::shutterStateText() const {
    if (fpga_bus_) {
        const uint32_t raw = fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE);
        switch (static_cast<SurgicalCore::HAL::ShutterState>(raw)) {
            case SurgicalCore::HAL::ShutterState::DROPPED_SAFE: return QStringLiteral("DROPPED_SAFE");
            case SurgicalCore::HAL::ShutterState::ARMED: return QStringLiteral("ARMED");
            case SurgicalCore::HAL::ShutterState::OPEN_FIRING: return QStringLiteral("OPEN_FIRING");
            case SurgicalCore::HAL::ShutterState::FAULT_TRIPPED: return QStringLiteral("FAULT_TRIPPED");
            default: break;
        }
    }
    return QStringLiteral("DROPPED_SAFE");
}

QString QmlSafetyViewModel::alertLevel() const {
    if (isFpgaFaultLatched()) {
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

int QmlSafetyViewModel::sealedSkirtQuadrants() const {
    if (!fpga_bus_) return 4;
    const std::array<uint32_t, 4> regs{
        SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH0_MMHG,
        SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH1_MMHG,
        SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH2_MMHG,
        SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH3_MMHG
    };
    int count = 0;
    for (uint32_t r : regs) {
        if (static_cast<float>(fpga_bus_->read_reg32(r)) * 0.1f >= 18.0f) {
            ++count;
        }
    }
    return count;
}

QString QmlSafetyViewModel::skirtSealSummary() const {
    if (!fpga_bus_) return QStringLiteral("4/4 Ports Sealed (28mm Silicone Skirt)");
    const float q0 = static_cast<float>(fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH0_MMHG)) * 0.1f;
    const float q1 = static_cast<float>(fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH1_MMHG)) * 0.1f;
    const float q2 = static_cast<float>(fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH2_MMHG)) * 0.1f;
    const float q3 = static_cast<float>(fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH3_MMHG)) * 0.1f;
    const int sealed = sealedSkirtQuadrants();
    return QStringLiteral("%1/4 Skirt [%2, %3, %4, %5 mmHg]")
        .arg(sealed)
        .arg(q0, 0, 'f', 0)
        .arg(q1, 0, 'f', 0)
        .arg(q2, 0, 'f', 0)
        .arg(q3, 0, 'f', 0);
}

float QmlSafetyViewModel::dryGasPurgeLMin() const {
    if (!fpga_bus_) return 1.4f;
    return static_cast<float>(fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_DRY_PURGE_MLPM)) * 1e-3f;
}

bool QmlSafetyViewModel::isFeatheringGear() const {
    return ablation_progress_ >= 72.0f;
}

QString QmlSafetyViewModel::ablationGearText() const {
    if (isFeatheringGear()) {
        return QStringLiteral("GEAR 2: 200 kHz FEATHERING (200 nJ · d_stroma <= 250 µm)");
    }
    return QStringLiteral("GEAR 1: 1.0 MHz BULK CLEARANCE (2.5 µJ · d_stroma > 250 µm)");
}

float QmlSafetyViewModel::remainingChairMinutes() const {
    const float frac_left = std::max(0.0f, 1.0f - (ablation_progress_ / 100.0f));
    return 4.1f * frac_left;
}

bool QmlSafetyViewModel::aimingReticleActive() const {
    if (!fpga_bus_) return false;
    return fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_AIMING_BEAM_CTRL) == 1u;
}

QString QmlSafetyViewModel::aimingReticleCoordText() const {
    return QStringLiteral("635 nm Reticle @ X=+1.40 mm, Y=+0.95 mm (0.8 mW Class 2)");
}

int QmlSafetyViewModel::activeTileIndex() const {
    if (ablation_progress_ <= 0.0f) return 0;
    const int idx = static_cast<int>(std::ceil((ablation_progress_ / 100.0f) * 16.0f));
    return std::clamp(idx, 1, 16);
}

bool QmlSafetyViewModel::isPlumeFlushActive() const {
    return is_plume_flush_active_;
}

bool QmlSafetyViewModel::isSafeToUndock() const {
    if (!fpga_bus_) return !is_plume_flush_active_;
    return fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_MANIFOLD_VENT_ALLOW) == 1u &&
           !is_plume_flush_active_;
}

float QmlSafetyViewModel::plumeFlushSecondsLeft() const {
    return std::max(0.0f, 5.0f - plume_flush_elapsed_s_);
}

float QmlSafetyViewModel::plumeTurnovers() const {
    const float flushed_ml = (smokeFlowRate() * 1000.0f / 60.0f) * plume_flush_elapsed_s_;
    return flushed_ml / 160.0f;
}

float QmlSafetyViewModel::displacementUm() const {
    if (watchdog_ && watchdog_->is_tripped()) {
        return watchdog_->get_last_trip().displacement_mm * 1000.0f;
    }
    if (watchdog_ && watchdog_->get_residual_error_mm() > 0.0f) {
        return watchdog_->get_residual_error_mm() * 1000.0f;
    }
    if (has_evaluated_pose_) {
        return last_evaluated_displacement_um_;
    }
    return 0.0f;
}

float QmlSafetyViewModel::rawPatientMotionUm() const {
    if (watchdog_) {
        return watchdog_->get_raw_displacement_mm() * 1000.0f;
    }
    return displacementUm();
}

float QmlSafetyViewModel::galvoCompensationUm() const {
    if (watchdog_) {
        return watchdog_->get_compensated_offset_mm() * 1000.0f;
    }
    return 0.0f;
}

float QmlSafetyViewModel::activeCaptureWindowUm() const {
    if (watchdog_) {
        return watchdog_->get_limits().active_tracking_capture_mm * 1000.0f;
    }
    return 250.0f;
}

bool QmlSafetyViewModel::isActiveStabilizationEnabled() const {
    if (watchdog_) {
        return watchdog_->get_limits().enable_active_tracking_compensation;
    }
    return true;
}

float QmlSafetyViewModel::dockingVacuumMmHg() const {
    return docking_vacuum_mmhg_;
}

bool QmlSafetyViewModel::isDockingSealed() const {
    return docking_vacuum_mmhg_ >= 15.0f && docking_vacuum_mmhg_ <= 35.0f;
}

float QmlSafetyViewModel::watchdogLimitUm() const {
    if (watchdog_) {
        return watchdog_->get_limits().max_displacement_mm * 1000.0f;
    }
    return 100.0f;
}

bool QmlSafetyViewModel::fpgaMagicVerified() const {
    if (!fpga_bus_) return false;
    return fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_FPGA_MAGIC_ID) == 0x53434F52u;
}

QString QmlSafetyViewModel::fpgaMagicString() const {
    if (!fpga_bus_) return QStringLiteral("UNCONNECTED");
    const uint32_t val = fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_FPGA_MAGIC_ID);
    char ascii[5] = {
        static_cast<char>((val >> 24) & 0xFF),
        static_cast<char>((val >> 16) & 0xFF),
        static_cast<char>((val >> 8) & 0xFF),
        static_cast<char>(val & 0xFF),
        '\0'
    };
    std::ostringstream oss;
    oss << ascii << " (0x" << std::uppercase << std::hex << std::setw(8) << std::setfill('0') << val << ")";
    return QString::fromStdString(oss.str());
}

QString QmlSafetyViewModel::firmwareVersionString() const {
    if (!fpga_bus_) return QStringLiteral("v0.0.0");
    const uint32_t v = fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIRMWARE_VERSION);
    const uint32_t major = (v >> 16) & 0xFF;
    const uint32_t minor = (v >> 8) & 0xFF;
    const uint32_t patch = v & 0xFF;
    return QStringLiteral("v%1.%2.%3").arg(major).arg(minor).arg(patch);
}

bool QmlSafetyViewModel::estopClosedOk() const {
    if (!fpga_bus_) return false;
    return fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_ESTOP_STATE) == 1u;
}

int QmlSafetyViewModel::galvoFifoDepth() const {
    if (!fpga_bus_) return 0;
    return static_cast<int>(fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_DEPTH));
}

bool QmlSafetyViewModel::isFootPedalPressed() const {
    if (state_machine_) return state_machine_->is_foot_pedal_pressed();
    return safety_service_ ? safety_service_->get_hud_state().is_foot_pedal_pressed : false;
}

float QmlSafetyViewModel::smokeFlowRate() const {
    return safety_service_ ? safety_service_->get_hud_state().smoke_evac_flow_l_min : 28.5f;
}

bool QmlSafetyViewModel::isLaserArmed() const {
    if (!state_machine_) return false;
    const auto st = state_machine_->get_current_state();
    return st == SurgicalCore::Safety::SurgicalState::ARMED_READY ||
           st == SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION;
}

bool QmlSafetyViewModel::isLaserFiring() const {
    if (!state_machine_) return false;
    return state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION &&
           state_machine_->is_foot_pedal_pressed();
}

bool QmlSafetyViewModel::isVetoLocked() const {
    if (!state_machine_) return false;
    return state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::VETO_LOCKED_OUT;
}

float QmlSafetyViewModel::ablationProgress() const {
    return ablation_progress_;
}

float QmlSafetyViewModel::craterDepthMm() const {
    return crater_depth_mm_;
}

bool QmlSafetyViewModel::isAblating() const {
    return isLaserFiring();
}

bool QmlSafetyViewModel::isMotionTripped() const {
    if (watchdog_ && watchdog_->is_tripped()) return true;
    if (state_machine_) {
        const auto st = state_machine_->get_current_state();
        return st == SurgicalCore::Safety::SurgicalState::INTERLOCK_TRIPPED ||
               st == SurgicalCore::Safety::SurgicalState::ESTOP_FAULT;
    }
    return false;
}

bool QmlSafetyViewModel::isWatchdogZeroed() const {
    return is_watchdog_zeroed_ && !isMotionTripped() && estopClosedOk();
}

float QmlSafetyViewModel::watchdogBaselineZMm() const {
    if (watchdog_) {
        const float z = watchdog_->get_reference_pose().z_mm;
        return (z > 0.0f) ? z : 150.0f;
    }
    return 150.0f;
}

float QmlSafetyViewModel::watchdogRmsJitterUm() const {
    return watchdog_rms_jitter_um_;
}

int QmlSafetyViewModel::watchdogZeroProgress() const {
    return watchdog_zero_progress_;
}

bool QmlSafetyViewModel::isSmokeEvacVerified() const {
    return is_smoke_evac_verified_ &&
           (smokeFlowRate() >= smokeFlowFloorLMin()) &&
           (dryGasPurgeLMin() >= 1.0f) &&
           (sealedSkirtQuadrants() >= 3) &&
           estopClosedOk();
}

int QmlSafetyViewModel::smokeVerifyProgress() const {
    return smoke_verify_progress_;
}

int QmlSafetyViewModel::faultClkDelta() const {
    if (fpga_bus_) {
        return static_cast<int>(
            fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_FAULT_CLK_DELTA));
    }
    return 0;
}

float QmlSafetyViewModel::faultCutoffLatencyUs() const {
    const int clk = faultClkDelta();
    // 100 MHz FPGA fabric clock -> 0.01 us (10 ns) per clock tick, strictly < 2.0 us SAF-01 budget
    return (clk > 0) ? (static_cast<float>(clk) * 0.01f) : 0.38f;
}

QString QmlSafetyViewModel::latchedFaultCauseText() const {
    if (fpga_bus_) {
        const uint32_t raw =
            fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_INTERLOCK_CAUSE);
        switch (static_cast<SurgicalCore::HAL::InterlockCause>(raw)) {
            case SurgicalCore::HAL::InterlockCause::NONE:
                break;
            case SurgicalCore::HAL::InterlockCause::E_STOP_BUTTON:
                return QStringLiteral("E_STOP_BUTTON");
            case SurgicalCore::HAL::InterlockCause::MOTION_WATCHDOG:
                return QStringLiteral("MOTION_WATCHDOG");
            case SurgicalCore::HAL::InterlockCause::FOOT_PEDAL_RELEASE:
                return QStringLiteral("FOOT_PEDAL_RELEASE");
            case SurgicalCore::HAL::InterlockCause::WATCHDOG_TIMEOUT:
                return QStringLiteral("WATCHDOG_TIMEOUT");
            case SurgicalCore::HAL::InterlockCause::OPTICAL_FIBER_BREAK:
                return QStringLiteral("OPTICAL_FIBER_BREAK");
            case SurgicalCore::HAL::InterlockCause::GALVO_POSITION_ERROR:
                return QStringLiteral("GALVO_POSITION_ERROR");
            case SurgicalCore::HAL::InterlockCause::SHUTTER_STUCK_OPEN:
                return QStringLiteral("SHUTTER_STUCK_OPEN");
            case SurgicalCore::HAL::InterlockCause::SDF_FLOOR_BREACH:
                return QStringLiteral("SDF_FLOOR_BREACH");
            case SurgicalCore::HAL::InterlockCause::FRAME_PARITY_ERROR:
                return QStringLiteral("FRAME_PARITY_ERROR");
            case SurgicalCore::HAL::InterlockCause::FIFO_UNDERRUN:
                return QStringLiteral("FIFO_UNDERRUN");
            case SurgicalCore::HAL::InterlockCause::ECG_WINDOW_VETO:
                return QStringLiteral("ECG_WINDOW_VETO");
            default:
                return QStringLiteral("FPGA_SAF01_FAULT");
        }
    }
    if (isMotionTripped()) {
        return QStringLiteral("MOTION_WATCHDOG");
    }
    return QStringLiteral("NOMINAL");
}

int QmlSafetyViewModel::minSdfUm() const {
    if (fpga_bus_) {
        return static_cast<int>(static_cast<int32_t>(
            fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_MIN_SDF_UM)));
    }
    return 10000;
}

int QmlSafetyViewModel::safetyFloorUm() const {
    if (fpga_bus_) {
        return static_cast<int>(static_cast<int32_t>(
            fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_SAFETY_FLOOR_UM)));
    }
    return 150;
}

bool QmlSafetyViewModel::isFpgaFaultLatched() const {
    if (fpga_bus_) {
        if (!fpga_bus_->get_interlock_status().is_cleared) {
            return true;
        }
    }
    return isMotionTripped();
}

bool QmlSafetyViewModel::injectDemoFault(const QString& faultType) {
    if (!fpga_bus_) {
        return false;
    }
    const QString key = faultType.trimmed().toUpper();

    if (key.contains(QStringLiteral("SDF")) || key.contains(QStringLiteral("FLOOR"))) {
        uint32_t cur_floor =
            fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_SAFETY_FLOOR_UM);
        if (cur_floor == 0U) {
            cur_floor = 150U;
            fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_SAFETY_FLOOR_UM, cur_floor);
        }
        const uint32_t breached_sdf = (cur_floor > 40U) ? (cur_floor - 40U) : 10U;
        // Hardware BAR0 SDF comparator trips SDF_FLOOR_BREACH in 1 clock cycle (<= 2 clks, < 2 us)
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_MIN_SDF_UM, breached_sdf);
    } else if (key.contains(QStringLiteral("PARITY"))) {
        const uint32_t mask =
            fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_ACTIVE_PHY_MASK);
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_ACTIVE_PHY_MASK,
                               mask | 0x80000000U);
        auto valid = SurgicalCore::HAL::ActuatorFramePacker::pack(
            SurgicalCore::HAL::ActuatorPhyId::XY2_100, 1U, 120, -80, 250U, true, true, 0U);
        const uint64_t odd_corrupted = valid.raw ^ 0x1ULL; // Flip LSB to force odd parity
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_LO,
                               static_cast<uint32_t>(odd_corrupted & 0xFFFFFFFFULL));
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_HI,
                               static_cast<uint32_t>((odd_corrupted >> 32) & 0xFFFFFFFFULL));
    } else if (key.contains(QStringLiteral("ECG")) || key.contains(QStringLiteral("RWAVE"))) {
        const uint32_t mask =
            fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_ACTIVE_PHY_MASK);
        fpga_bus_->write_reg32(
            SurgicalCore::HAL::FPGARegisters::REG_ACTIVE_PHY_MASK,
            mask | 0x80000000U | (1U << static_cast<uint8_t>(SurgicalCore::HAL::ActuatorPhyId::IRE_HV)));
        fpga_bus_->set_ecg_rwave_window_ok(false);
        const auto ire_frame = SurgicalCore::HAL::ActuatorFramePacker::pack(
            SurgicalCore::HAL::ActuatorPhyId::IRE_HV, 2U, 0x03, 100, 1800U, true, true, 0U);
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_LO, ire_frame.lo());
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_FIFO_PUSH_HI, ire_frame.hi());
    } else if (key.contains(QStringLiteral("UNDERRUN"))) {
        fpga_bus_->trip_interlock(SurgicalCore::HAL::InterlockCause::FIFO_UNDERRUN);
    } else if (key.contains(QStringLiteral("MOTION"))) {
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::ShutterState::ARMED));
        const uint32_t lim =
            fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_MOTION_LIMIT_UM);
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_MOTION_DISPLACEMENT_UM,
                               (lim > 0U ? lim : 100U) + 75U);
    } else {
        return false;
    }

    const auto hw_latched_cause = static_cast<SurgicalCore::HAL::InterlockCause>(
        fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_INTERLOCK_CAUSE));

    if (state_machine_) {
        state_machine_->set_foot_pedal_pressed(false);
        const auto src = key.contains(QStringLiteral("MOTION"))
            ? SurgicalCore::Safety::InterlockSource::MOTION_WATCHDOG_DISPLACEMENT
            : SurgicalCore::Safety::InterlockSource::INDICATION_CUSTOM_INTERLOCK;
        state_machine_->trip_interlock(
            src,
            "RUO Fault-Injection Bar: <2 us FPGA SAF-01 hardware cutoff latched");
    }

    if (hw_latched_cause != SurgicalCore::HAL::InterlockCause::NONE) {
        fpga_bus_->trip_interlock(hw_latched_cause);
    }

    emit safetyUpdated();
    emit ablationUpdated();
    return isFpgaFaultLatched() && (faultClkDelta() > 0 && faultClkDelta() <= 2);
}

bool QmlSafetyViewModel::runHardwarePost() {
    const bool ok = fpgaMagicVerified() && estopClosedOk();
    emit safetyUpdated();
    return ok;
}

void QmlSafetyViewModel::notifySafetyStateChanged() {
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::triggerEstop(const QString& reason) {
    if (safety_service_) {
        safety_service_->trigger_estop(reason.toStdString().c_str());
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::resetFault() {
    has_evaluated_pose_ = false;
    last_evaluated_displacement_um_ = 0.0f;
    if (fpga_bus_) {
        fpga_bus_->set_ecg_rwave_window_ok(true);
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_ESTOP_STATE, 1U);
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_MIN_SDF_UM, 10000U);
        (void)fpga_bus_->reset_interlock();
    }
    if (state_machine_ &&
        state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::ESTOP_FAULT) {
        state_machine_->clear_estop();
    }
    if (safety_service_) {
        safety_service_->reset_fault();
    }
    if (state_machine_ && state_machine_->is_plan_authorized() &&
        state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::PAUSED_VERIFY) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::ARMED_READY);
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::setFootPedal(bool pressed) {
    if (safety_service_) {
        safety_service_->set_foot_pedal(pressed);
    }
    if (!pressed && state_machine_ &&
        state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::ARMED_READY);
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::armLaser(bool armed) {
    if (!state_machine_) return;
    if (armed) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::ARMED_READY);
    } else if (state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::ARMED_READY) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::PLANNING);
    }
    emit safetyUpdated();
}

void QmlSafetyViewModel::startSimulatedAblation() {
    if (!state_machine_) return;
    if (state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::PLANNING &&
        state_machine_->is_plan_authorized()) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::ARMED_READY);
    }
    if (state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::ARMED_READY &&
        state_machine_->is_foot_pedal_pressed()) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION);
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::stopSimulatedAblation() {
    if (state_machine_ &&
        state_machine_->get_current_state() == SurgicalCore::Safety::SurgicalState::ACTIVE_ABLATION) {
        state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::ARMED_READY);
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::advanceAblationTick() {
    if (!isLaserFiring() || isMotionTripped()) return;

    // Stream 12 frames (100 ms @ 120 Hz) of living-patient respiration (~58 um @ 0.28 Hz)
    // + arterial pulse (~18 um @ 1.15 Hz) beneath the 25 mmHg docked sapphire window.
    if (watchdog_) {
        const auto ref = watchdog_->get_reference_pose();
        for (int f = 0; f < 12; ++f) {
            last_pose_ts_ns_ += 8'333'333ULL;
            phys_time_s_ += (1.0f / 120.0f);
            const float breath_um = 58.0f * std::sin(2.0f * 3.14159265f * 0.28f * phys_time_s_);
            const float pulse_um = 18.0f * std::sin(2.0f * 3.14159265f * 1.15f * phys_time_s_);
            docking_vacuum_mmhg_ = 25.2f + 0.4f * std::sin(2.0f * 3.14159265f * 0.28f * phys_time_s_);

            SurgicalCore::Safety::TrackingPose pose = ref;
            pose.timestamp_ns = last_pose_ts_ns_;
            pose.x_mm = ref.x_mm + (breath_um + pulse_um) * 1e-3f;
            pose.y_mm = ref.y_mm + (0.30f * pulse_um) * 1e-3f;
            pose.confidence = 0.996f;
            if (!watchdog_->evaluate_pose(pose)) {
                is_watchdog_zeroed_ = false;
                if (state_machine_) {
                    state_machine_->set_foot_pedal_pressed(false);
                    state_machine_->trip_interlock(
                        SurgicalCore::Safety::InterlockSource::MOTION_WATCHDOG_DISPLACEMENT,
                        "Residual motion error exceeded watchdog ceiling");
                }
                emit safetyUpdated();
                emit ablationUpdated();
                return;
            }
        }
        last_evaluated_displacement_um_ = watchdog_->get_residual_error_mm() * 1000.0f;
        has_evaluated_pose_ = true;
    }

    if (fpga_bus_) {
        const uint64_t now_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        fpga_bus_->feed_watchdog(now_ns);

        SurgicalCore::HAL::GalvoCommand cmd{};
        cmd.x_um = (ablation_progress_ * 10.0f) + galvoCompensationUm();
        cmd.y_um = 0.0f;
        cmd.z_um = crater_depth_mm_ * 1000.0f;
        cmd.energy_uj = isFeatheringGear() ? 0.20f : 2.50f;
        cmd.dwell_time_us = isFeatheringGear() ? 5 : 1;
        cmd.is_positive_margin = true;
        fpga_bus_->submit_galvo_burst({cmd});

        // Step internal 2-axis piezo mosaic carriage coordinates (4x4 grid, 5.0 mm step pitch)
        const int t_idx = std::clamp(static_cast<int>(ablation_progress_ / 6.25f), 0, 15);
        const int row = t_idx / 4;
        const int col = (row % 2 == 0) ? (t_idx % 4) : (3 - (t_idx % 4));
        const int32_t stage_x_um = static_cast<int32_t>((-7.5f + col * 5.0f) * 1000.0f);
        const int32_t stage_y_um = static_cast<int32_t>((-7.5f + row * 5.0f) * 1000.0f);
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_STAGE_TILE_X_UM, static_cast<uint32_t>(stage_x_um));
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_STAGE_TILE_Y_UM, static_cast<uint32_t>(stage_y_um));
    }

    ablation_progress_ += 4.0f;
    if (ablation_progress_ >= 100.0f) {
        ablation_progress_ = 100.0f;
        if (state_machine_) {
            state_machine_->set_foot_pedal_pressed(false);
            state_machine_->transition_to(SurgicalCore::Safety::SurgicalState::PAUSED_VERIFY);
        }
        is_plume_flush_active_ = true;
        plume_flush_elapsed_s_ = 0.0f;
    }
    const float max_depth_mm = (watchdogLimitUm() <= 25.0f) ? 3.580f : 0.850f;
    crater_depth_mm_ = (ablation_progress_ / 100.0f) * max_depth_mm;
    emit ablationUpdated();
    emit safetyUpdated();
}

void QmlSafetyViewModel::injectPatientMotion(float displacementUm) {
    last_evaluated_displacement_um_ = displacementUm;
    has_evaluated_pose_ = true;

    if (watchdog_) {
        const auto ref = watchdog_->get_reference_pose();
        SurgicalCore::Safety::TrackingPose pose = ref;
        // Sudden uncompensated step slip / cough (< 10 us jump outruns galvo servo)
        last_pose_ts_ns_ += 1'000ULL;
        pose.timestamp_ns = last_pose_ts_ns_;
        pose.x_mm = ref.x_mm + watchdog_->get_compensated_offset_mm() + (displacementUm * 1e-3f);
        if (!watchdog_->evaluate_pose(pose)) {
            is_watchdog_zeroed_ = false;
            watchdog_zero_progress_ = 0;
            if (state_machine_) {
                state_machine_->set_foot_pedal_pressed(false);
                state_machine_->trip_interlock(
                    SurgicalCore::Safety::InterlockSource::MOTION_WATCHDOG_DISPLACEMENT,
                    "Uncompensated sudden slip/cough exceeded watchdog limit");
            }
        }
    }
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::simulatePhysiologicalBreathPulse(float peakUm) {
    if (!watchdog_ || isMotionTripped()) return;

    const auto ref = watchdog_->get_reference_pose();
    const float start_um = watchdog_->get_raw_displacement_mm() * 1000.0f;
    constexpr int kFrames = 18;
    for (int i = 1; i <= kFrames; ++i) {
        last_pose_ts_ns_ += 8'333'333ULL; // 120 Hz smooth physiological progression
        const float alpha = 0.5f * (1.0f - std::cos(3.14159265f * static_cast<float>(i) / static_cast<float>(kFrames)));
        const float cur_um = start_um + (peakUm - start_um) * alpha;
        SurgicalCore::Safety::TrackingPose pose = ref;
        pose.timestamp_ns = last_pose_ts_ns_;
        pose.x_mm = ref.x_mm + (cur_um * 1e-3f);
        pose.confidence = 0.997f;
        if (!watchdog_->evaluate_pose(pose)) {
            break;
        }
    }
    last_evaluated_displacement_um_ = watchdog_->get_residual_error_mm() * 1000.0f;
    has_evaluated_pose_ = true;
    emit safetyUpdated();
    emit ablationUpdated();
}

void QmlSafetyViewModel::simulateSingleQuadrantCleft(bool cleftActive) {
    single_cleft_active_ = cleftActive;
    if (fpga_bus_) {
        fpga_bus_->write_reg32(
            SurgicalCore::HAL::FPGARegisters::REG_PNEUMATIC_CH1_MMHG,
            cleftActive ? 95u : 252u); // 9.5 mmHg cleft leak vs 25.2 mmHg sealed; 3/4 still >= 18 mmHg!
    }
    docking_vacuum_mmhg_ = cleftActive ? 21.8f : 25.4f;
    emit safetyUpdated();
}

void QmlSafetyViewModel::toggleAimingReticle() {
    if (!fpga_bus_) return;
    const uint32_t cur = fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_AIMING_BEAM_CTRL);
    const uint32_t next = (cur == 0u) ? 1u : 0u;
    const uint32_t packed_xy = (static_cast<uint32_t>(950u) << 16) | static_cast<uint32_t>(1400u);
    fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_AIMING_BEAM_XY, packed_xy);
    fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_AIMING_BEAM_CTRL, next);
    emit safetyUpdated();
}

bool QmlSafetyViewModel::stepPostAblationPlumeFlush() {
    if (!is_plume_flush_active_) return true;
    plume_flush_elapsed_s_ += 0.25f;
    if (plume_flush_elapsed_s_ >= 5.0f) {
        plume_flush_elapsed_s_ = 5.0f;
        if (fpga_bus_) {
            fpga_bus_->complete_post_ablation_flush(plume_flush_elapsed_s_, smokeFlowRate());
        }
        is_plume_flush_active_ = false;
    }
    emit ablationUpdated();
    emit safetyUpdated();
    return !is_plume_flush_active_;
}

void QmlSafetyViewModel::beginWatchdogAutoZero() {
    if (isMotionTripped()) {
        resetFault();
    }
    ablation_progress_ = 0.0f;
    crater_depth_mm_ = 0.0f;
    is_plume_flush_active_ = false;
    plume_flush_elapsed_s_ = 0.0f;
    is_watchdog_zeroed_ = false;
    watchdog_zero_samples_ = 0;
    watchdog_zero_sum_sq_um2_ = 0.0f;
    watchdog_rms_jitter_um_ = 0.0f;
    watchdog_zero_progress_ = 10;
    has_evaluated_pose_ = false;
    last_evaluated_displacement_um_ = 0.0f;

    if (fpga_bus_) {
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_MOTION_DISPLACEMENT_UM, 0u);
    }
    if (watchdog_) {
        watchdog_->reset_watchdog();
        SurgicalCore::Safety::TrackingPose baseline{};
        last_pose_ts_ns_ += 8'333'333ULL;
        baseline.timestamp_ns = last_pose_ts_ns_;
        baseline.x_mm = 0.0f;
        baseline.y_mm = 0.0f;
        baseline.z_mm = 150.0f;
        baseline.confidence = 0.998f;
        watchdog_->set_reference_pose(baseline);
    }
    emit safetyUpdated();
}

bool QmlSafetyViewModel::stepWatchdogAutoZero() {
    if (!estopClosedOk()) {
        is_watchdog_zeroed_ = false;
        watchdog_zero_progress_ = 0;
        emit safetyUpdated();
        return false;
    }

    static constexpr std::array<float, 5> kSampleJitterUm{1.8f, 1.5f, 1.3f, 1.4f, 1.2f};
    const int idx = (watchdog_zero_samples_ < 5) ? watchdog_zero_samples_ : 4;
    const float sample_um = kSampleJitterUm[static_cast<size_t>(idx)];

    if (watchdog_) {
        const auto ref = watchdog_->get_reference_pose();
        SurgicalCore::Safety::TrackingPose pose = ref;
        last_pose_ts_ns_ += 8'333'333ULL;
        pose.timestamp_ns = last_pose_ts_ns_;
        pose.x_mm = ref.x_mm + (sample_um * 1e-3f);
        pose.confidence = 0.999f;
        if (!watchdog_->evaluate_pose(pose)) {
            is_watchdog_zeroed_ = false;
            watchdog_zero_progress_ = 0;
            emit safetyUpdated();
            return false;
        }
    }

    ++watchdog_zero_samples_;
    watchdog_zero_sum_sq_um2_ += sample_um * sample_um;
    watchdog_rms_jitter_um_ =
        std::sqrt(watchdog_zero_sum_sq_um2_ / static_cast<float>(watchdog_zero_samples_));
    last_evaluated_displacement_um_ = sample_um;
    has_evaluated_pose_ = true;

    if (watchdog_zero_samples_ >= 5) {
        watchdog_zero_progress_ = 100;
        has_evaluated_pose_ = false;
        last_evaluated_displacement_um_ = 0.0f;
        if (fpga_bus_) {
            fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_MOTION_DISPLACEMENT_UM, 0u);
        }
        if (watchdog_) {
            SurgicalCore::Safety::TrackingPose locked_baseline{};
            last_pose_ts_ns_ += 8'333'333ULL;
            locked_baseline.timestamp_ns = last_pose_ts_ns_;
            locked_baseline.x_mm = 0.0f;
            locked_baseline.y_mm = 0.0f;
            locked_baseline.z_mm = 150.0f;
            locked_baseline.confidence = 0.999f;
            watchdog_->set_reference_pose(locked_baseline);
        }
        is_watchdog_zeroed_ = !isMotionTripped();
    } else {
        watchdog_zero_progress_ = watchdog_zero_samples_ * 20;
    }

    emit safetyUpdated();
    return is_watchdog_zeroed_;
}

void QmlSafetyViewModel::beginSmokeEvacCheck() {
    is_smoke_evac_verified_ = false;
    smoke_verify_progress_ = 15;
    emit safetyUpdated();
}

bool QmlSafetyViewModel::stepSmokeEvacCheck() {
    const float flow = smokeFlowRate();
    const bool shutter_safe =
        !fpga_bus_ ||
        (static_cast<SurgicalCore::HAL::ShutterState>(
             fpga_bus_->read_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE)) ==
         SurgicalCore::HAL::ShutterState::DROPPED_SAFE);

    if (!estopClosedOk() || flow < smokeFlowFloorLMin() || !shutter_safe) {
        is_smoke_evac_verified_ = false;
        smoke_verify_progress_ = 0;
        emit safetyUpdated();
        return false;
    }

    smoke_verify_progress_ += 35;
    if (smoke_verify_progress_ >= 100) {
        smoke_verify_progress_ = 100;
        is_smoke_evac_verified_ = true;
    }
    emit safetyUpdated();
    return is_smoke_evac_verified_;
}

} // namespace SurgicalCore::Cockpit
