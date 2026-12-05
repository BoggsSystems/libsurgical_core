#pragma once

#include "safety_interface.hpp"
#include "motion_watchdog.hpp"
#include "iec62304_state_machine.hpp"
#include "fault_injection_harness.hpp"
#include "fpga_bus_interface.hpp"

#include <memory>

namespace SurgicalCore::Safety {

class SafetyFactory {
public:
    static std::shared_ptr<IMotionWatchdog> create_motion_watchdog(const MotionLimits& limits = MotionLimits{}) {
        auto watchdog = std::make_shared<MotionWatchdog>();
        watchdog->configure_limits(limits);
        return watchdog;
    }

    static std::shared_ptr<IIEC62304StateMachine> create_state_machine(
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus) {
        return std::make_shared<IEC62304StateMachine>(std::move(fpga_bus));
    }

    static std::unique_ptr<FaultInjectionHarness> create_fault_injection_harness(
        std::shared_ptr<IMotionWatchdog> watchdog,
        std::shared_ptr<IIEC62304StateMachine> state_machine,
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus) {
        return std::make_unique<FaultInjectionHarness>(
            std::move(watchdog), std::move(state_machine), std::move(fpga_bus));
    }
};

} // namespace SurgicalCore::Safety
