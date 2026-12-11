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
    adapters/kuka_fri_udp_driver.cpp
    adapters/franka_fci_udp_driver.cpp
)
