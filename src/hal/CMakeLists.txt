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
    ${HAL_DRIVERS_DIR}/hal_driver_registry.cpp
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
    ${HAL_INCLUDE_DIR}/telemetry_sink_interface.hpp
    ${HAL_INCLUDE_DIR}/hal_driver_registry.hpp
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
    ${SURGICAL_CORE_ROOT_DIR}/include
    ${HAL_INCLUDE_DIR} 
    ${HAL_VIRTUAL_DIR}
    ${HAL_LINUX_DIR}
    ${HAL_DRIVER_DIR}
    $<$<BOOL:${verilator_FOUND}>:${CMAKE_CURRENT_SOURCE_DIR}/verilator>
)
target_link_libraries(surgical_hal PUBLIC ${CMAKE_DL_LIBS})
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_libraries(surgical_hal PUBLIC rt)
endif()

if(verilator_FOUND)
    # -------------------------------------------------------------------------------------------
    # SC-200 REV 2.2 cycle-accurate RTL models (Verilator)
    #   Vsc_artix7_pcie_top : full Artix-7 XC7A100T physical top (sc_artix7_pcie_top.sv)
    #                         -> sc_pcie_axi_bridge.sv (125 MHz <-> 100 MHz CDC)
    #                         -> sc_fpga_top.sv + every RTL submodule,
    #                         with the Xilinx pcie_7x_0 Gen2 x4 hard block replaced by the
    #                         simulation-only endpoint model pcie_7x_0_sim_stub.sv (SC200_PCIE_SIM).
    #                         Backs VerilatorFPGABus (real 64-bit MWr / MRd / CplD TLPs).
    #   Vsc_fpga_diag_fat   : Stage-8A factory diagnostic bitstream top (sc_fpga_diag_fat.sv).
    # -------------------------------------------------------------------------------------------
    set(RTL_DIR ${SURGICAL_CORE_ROOT_DIR}/hardware/rtl)
    set(SC200_PCIE_LINK_WIDTH 4 CACHE STRING "SC-200 PCIe Gen2 link width for the Verilator model (1, 2 or 4)")
    set_property(CACHE SC200_PCIE_LINK_WIDTH PROPERTY STRINGS 1 2 4)

    set(SC_RTL_CORE_SOURCES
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

    add_library(surgical_hal_rtl_models STATIC ${CMAKE_CURRENT_SOURCE_DIR}/verilator/sc_verilated_runtime.cpp)
    verilate(surgical_hal_rtl_models
        PREFIX Vsc_artix7_pcie_top
        TOP_MODULE sc_artix7_pcie_top
        VERILATOR_ARGS -DSC200_PCIE_SIM -GPCIE_LINK_WIDTH=${SC200_PCIE_LINK_WIDTH} -O3
        SOURCES
            ${SC_RTL_CORE_SOURCES}
            ${RTL_DIR}/sc_pcie_axi_bridge.sv
            ${RTL_DIR}/pcie_7x_0_sim_stub.sv
            ${RTL_DIR}/sc_artix7_pcie_top.sv
    )
    verilate(surgical_hal_rtl_models
        PREFIX Vsc_fpga_diag_fat
        TOP_MODULE sc_fpga_diag_fat
        VERILATOR_ARGS -O3
        SOURCES
            ${RTL_DIR}/sc_pkg.sv
            ${RTL_DIR}/sc_fpga_diag_fat.sv
    )
    # Generated C++ is third-party style code: keep it optimized and quiet regardless of build type
    target_compile_options(surgical_hal_rtl_models PRIVATE -O2 -w)

    target_link_libraries(surgical_hal PUBLIC surgical_hal_rtl_models)
    target_compile_definitions(surgical_hal PUBLIC
        SURGICAL_CORE_HAS_VERILATOR=1
        SC200_VERILATOR_PCIE_LINK_WIDTH=${SC200_PCIE_LINK_WIDTH})
endif()

target_sources(surgical_hal PRIVATE
    ${HAL_DRIVERS_DIR}/lab_adapters/thorlabs_oct_driver.cpp
    ${HAL_DRIVERS_DIR}/lab_adapters/verasonics_us_driver.cpp
    ${HAL_DRIVERS_DIR}/lab_adapters/openigtlink_driver.cpp
    ${HAL_INCLUDE_DIR}/lab_adapters/openigtlink_driver.hpp
    ${HAL_INCLUDE_DIR}/lab_adapters/openigtlink_simulator.hpp
)
