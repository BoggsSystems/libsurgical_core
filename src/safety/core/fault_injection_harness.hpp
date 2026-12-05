#pragma once

#include "safety_interface.hpp"
#include <memory>
#include <chrono>

namespace SurgicalCore::Safety {

struct FaultInjectionResult {
    bool trip_succeeded{false};
    float detection_latency_us{0.0f};
    InterlockSource detected_source{InterlockSource::NONE};
    SurgicalState resulting_state{SurgicalState::STANDBY};
};

class FaultInjectionHarness {
public:
    FaultInjectionHarness(
        std::shared_ptr<IMotionWatchdog> watchdog,
        std::shared_ptr<IIEC62304StateMachine> state_machine,
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus);

    // Injects patient sudden movement / tremor exceeding threshold (e.g. 0.25mm)
    FaultInjectionResult inject_motion_displacement(float displacement_x_mm, float displacement_y_mm, float displacement_z_mm);

    // Injects surgeon foot pedal release during active ablation
    FaultInjectionResult inject_foot_pedal_release();

    // Injects emergency stop mushroom button depression
    FaultInjectionResult inject_estop_button();

    // Injects optical fiber continuity rupture
    FaultInjectionResult inject_fiber_break();

    // Injects FPGA heartbeat stall (timeout)
    FaultInjectionResult inject_heartbeat_timeout(uint32_t wait_ms = 15);

private:
    std::shared_ptr<IMotionWatchdog> watchdog_;
    std::shared_ptr<IIEC62304StateMachine> state_machine_;
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus_;
};

} // namespace SurgicalCore::Safety
