cmake_minimum_required(VERSION 3.20)

add_library(surgical_robotics STATIC
    ethercat_frame.cpp
    ethercat_master_actuator_driver.cpp
    virtual_cia402_slave_twin.cpp
    robot_virtual_fixture_controller.cpp
)

target_include_directories(surgical_robotics PUBLIC
    ${SURGICAL_CORE_ROOT_DIR}/include
    ${SURGICAL_CORE_ROOT_DIR}/src/hal/include
    ${SURGICAL_CORE_ROOT_DIR}/src/engine/registration/include
)

target_link_libraries(surgical_robotics PUBLIC
    surgical_hal
    surgical_registration
)

target_sources(surgical_robotics PRIVATE
    adapters/dvrk_crtk_driver.cpp
    adapters/kuka_fri_udp_driver.cpp
    adapters/franka_fci_udp_driver.cpp
    lab_robot_arm_adapters.cpp
)

find_package(rclcpp QUIET)
find_package(geometry_msgs QUIET)
find_package(sensor_msgs QUIET)
find_package(std_msgs QUIET)
if(rclcpp_FOUND AND geometry_msgs_FOUND AND sensor_msgs_FOUND AND std_msgs_FOUND)
    message(STATUS "ROS 2 (rclcpp) found: enabling SURGICAL_CORE_HAS_ROS2 CRTK transport.")
    target_compile_definitions(surgical_robotics PUBLIC SURGICAL_CORE_HAS_ROS2=1)
    target_link_libraries(surgical_robotics PUBLIC
        rclcpp::rclcpp
        ${geometry_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
        ${std_msgs_TARGETS}
    )
else()
    message(STATUS "ROS 2 (rclcpp) not found: building dVRK CRTK with zero-dependency UdpJsonCrtkTransport.")
endif()
