#pragma once

#if __has_include("../detail/actuator_driver_interface.hpp")
#include "../detail/fpga_bus_interface.hpp"
#include "../detail/actuator_driver_interface.hpp"
#else
#include "../../../src/hal/include/fpga_bus_interface.hpp"
#include "../../../src/hal/include/actuator_driver_interface.hpp"
#endif

namespace SurgicalCore {

using HAL::ActuatorFramePacker;
using HAL::ActuatorPhyId;
using HAL::ActuatorSetpoint;
using HAL::IActuatorDriver;
using HAL::IFPGABus;
using HAL::InterlockCause;
using HAL::InterlockStatus;
using HAL::PackedActuatorFrame;

} // namespace SurgicalCore
