# CMakeLists.txt for Hardware Abstraction Layer (HAL)
project(SurgicalHAL CXX)

set(HAL_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)
set(HAL_VIRTUAL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/virtual)
set(HAL_DRIVERS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/drivers)
set(HAL_LINUX_DIR   ${CMAKE_CURRENT_SOURCE_DIR}/linux)
set(HAL_DRIVER_DIR  ${CMAKE_CURRENT_SOURCE_DIR}/linux_driver)

set(HAL_SOURCES
    ${HAL_VIRTUAL_DIR}/virtual_framegrabber.cpp
    ${HAL_VIRTUAL_DIR}/virtual_fpga_bus.cpp
    ${HAL_VIRTUAL_DIR}/virtual_stereo_camera.cpp
    ${HAL_VIRTUAL_DIR}/vhal_factory.cpp
    ${HAL_VIRTUAL_DIR}/sensor_multiplexer_ring.cpp
    ${HAL_VIRTUAL_DIR}/multimodal_sensor_twins.cpp
    ${HAL_VIRTUAL_DIR}/multimodal_actuator_drivers.cpp
    ${HAL_DRIVERS_DIR}/physical_sensor_drivers.cpp
    ${HAL_LINUX_DIR}/linux_fpga_bus.cpp
)

set(HAL_HEADERS
    ${HAL_INCLUDE_DIR}/framegrabber_interface.hpp
    ${HAL_INCLUDE_DIR}/fpga_bus_interface.hpp
    ${HAL_INCLUDE_DIR}/galvo_frame_packer.hpp
    ${HAL_INCLUDE_DIR}/stereo_camera_interface.hpp
    ${HAL_INCLUDE_DIR}/sensor_driver_interface.hpp
    ${HAL_INCLUDE_DIR}/actuator_driver_interface.hpp
    ${HAL_INCLUDE_DIR}/physical_sensor_drivers.hpp
    ${HAL_VIRTUAL_DIR}/lockfree_ring_buffer.hpp
    ${HAL_VIRTUAL_DIR}/virtual_framegrabber.hpp
    ${HAL_VIRTUAL_DIR}/virtual_fpga_bus.hpp
    ${HAL_VIRTUAL_DIR}/virtual_stereo_camera.hpp
    ${HAL_VIRTUAL_DIR}/vhal_factory.hpp
    ${HAL_VIRTUAL_DIR}/sensor_multiplexer_ring.hpp
    ${HAL_VIRTUAL_DIR}/multimodal_sensor_twins.hpp
    ${HAL_VIRTUAL_DIR}/multimodal_actuator_drivers.hpp
    ${HAL_LINUX_DIR}/linux_fpga_bus.hpp
    ${HAL_DRIVER_DIR}/surgical_fpga_uapi.h
)

find_package(verilator QUIET)
if(verilator_FOUND)
    message(STATUS "Verilator found. Enabling cycle-accurate VerilatorFPGABus backend.")
    set(HAL_VERILATOR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/verilator)
    list(APPEND HAL_SOURCES ${HAL_VERILATOR_DIR}/verilator_fpga_bus.cpp)
    list(APPEND HAL_HEADERS ${HAL_VERILATOR_DIR}/verilator_fpga_bus.hpp)
endif()

add_library(surgical_hal STATIC ${HAL_SOURCES} ${HAL_HEADERS})
target_include_directories(surgical_hal PUBLIC 
    ${HAL_INCLUDE_DIR} 
    ${HAL_VIRTUAL_DIR}
    ${HAL_LINUX_DIR}
    ${HAL_DRIVER_DIR}
    $<$<BOOL:${verilator_FOUND}>:${CMAKE_CURRENT_SOURCE_DIR}/verilator>
)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_libraries(surgical_hal PUBLIC rt)
endif()

if(verilator_FOUND)
    set(RTL_DIR ${SURGICAL_CORE_ROOT_DIR}/hardware/rtl)
    verilate(surgical_hal
        PREFIX Vsc_fpga_top
        TOP_MODULE sc_fpga_top
        SOURCES
            ${RTL_DIR}/sc_pkg.sv
            ${RTL_DIR}/sc_galvo_fifo.sv
            ${RTL_DIR}/sc_safety_saf01.sv
            ${RTL_DIR}/sc_pacer_20khz.sv
            ${RTL_DIR}/sc_xy2_100_phy.sv
            ${RTL_DIR}/sc_hifu_spi_phy.sv
            ${RTL_DIR}/sc_robot_canfd_phy.sv
            ${RTL_DIR}/sc_ire_hv_phy.sv
            ${RTL_DIR}/sc_actuator_demux.sv
            ${RTL_DIR}/sc_reg_axi_lite.sv
            ${RTL_DIR}/sc_fpga_top.sv
    )
    target_compile_definitions(surgical_hal PUBLIC SURGICAL_CORE_HAS_VERILATOR=1)
endif()
