#include "surgical_core/robotics/lab_robot_arm_adapters.hpp"

namespace SurgicalCore::Robotics {

void register_builtin_robotics_drivers(SurgicalCore::HAL::HalDriverRegistry& registry) {
    registry.register_robot_arm_driver(
        "kuka_fri_udp",
        [](const std::string& json_cfg) -> std::shared_ptr<IRobotArmDriver> {
            return create_kuka_fri_from_json(json_cfg);
        });

    registry.register_robot_arm_driver(
        "franka_fci_udp",
        [](const std::string& json_cfg) -> std::shared_ptr<IRobotArmDriver> {
            return create_franka_fci_from_json(json_cfg);
        });

    registry.register_robot_arm_driver(
        "dvrk_crtk",
        [](const std::string& json_cfg) -> std::shared_ptr<IRobotArmDriver> {
            return create_dvrk_crtk_arm_from_json(json_cfg);
        });

    registry.register_sensor_driver(
        "dvrk_crtk_sensor",
        [](const std::string& json_cfg) -> std::shared_ptr<SurgicalCore::HAL::ISensorDriver> {
            return create_dvrk_crtk_sensor_from_json(json_cfg);
        });

    registry.register_telemetry_sink(
        "ros2_crtk_sink",
        [](const std::string& json_cfg) -> std::shared_ptr<SurgicalCore::HAL::ITelemetrySink> {
            return create_ros2_crtk_sink_from_json(json_cfg);
        });
}

} // namespace SurgicalCore::Robotics
