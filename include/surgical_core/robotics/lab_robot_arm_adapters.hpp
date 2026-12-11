#pragma once

#include "surgical_core/hal/hal_driver_registry.hpp"
#include "surgical_core/robotics/robot_arm_driver_interface.hpp"
#include "surgical_core/robotics/adapters/kuka_fri_udp_driver.hpp"
#include "surgical_core/robotics/adapters/franka_fci_udp_driver.hpp"
#include "surgical_core/robotics/adapters/dvrk_crtk_driver.hpp"

namespace SurgicalCore::Robotics {

/**
 * @brief Idempotently registers built-in 7-DoF arm drivers, CRTK sensors, and
 *        ROS 2/CRTK telemetry sinks into `registry`.
 */
void register_builtin_robotics_drivers(SurgicalCore::HAL::HalDriverRegistry& registry);

} // namespace SurgicalCore::Robotics

namespace SurgicalCore {

using Robotics::DvrkCrtkArmDriver;
using Robotics::DvrkCrtkSensorDriver;
using Robotics::FrankaFciUdpDriver;
using Robotics::IRobotArmDriver;
using Robotics::KukaFriUdpDriver;
using Robotics::RobotArmCommand;
using Robotics::RobotArmSensorAdapter;
using Robotics::RobotArmState;
using Robotics::RobotControlMode;
using Robotics::RobotOperatingState;
using Robotics::Ros2CrtkTelemetrySink;
using Robotics::SimulatedDvrkCrtkPeer;
using Robotics::SimulatedFrankaFciPeer;
using Robotics::SimulatedKukaFriPeer;

} // namespace SurgicalCore
