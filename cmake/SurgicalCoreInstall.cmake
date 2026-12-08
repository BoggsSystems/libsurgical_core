# SurgicalCore OS v1.0 Public SDK Installation & Packaging Rules
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# 1. Install Public Umbrella SDK Headers (include/surgical_core/...)
install(
    DIRECTORY "${SURGICAL_CORE_ROOT_DIR}/include/surgical_core"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
)

# 2. Install Self-Contained Detail Headers Referenced by Public Umbrella Headers
install(
    FILES
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/sensor_driver_interface.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/actuator_driver_interface.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/fpga_bus_interface.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/lockfree_ring_buffer.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/sensor_multiplexer_ring.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/multimodal_sensor_twins.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/multimodal_actuator_drivers.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/virtual_fpga_bus.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/ai/include/onnx_container_guard.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/safety/include/blackbox_524b_recorder.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/benchmark/include/procedure_profile_runner.hpp"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/surgical_core/detail"
)

# 3. Install Static Libraries & Executables / Bundles
set(_SC_CANDIDATE_TARGETS
    surgical_hal
    surgical_reconstruction
    surgical_sim_core
    surgical_ai
    surgical_renderer
    surgical_registration
    surgical_ablation
    surgical_safety
    surgical_cockpit
    surgical_admin_portal
    surgical_benchmark
    surgical_cockpit_cli
    surgical_cockpit_gui
    surgical_sim
    surgical_benchmark_cli
)

set(_SC_INSTALL_TARGETS "")
foreach(_sc_tgt IN LISTS _SC_CANDIDATE_TARGETS)
    if(TARGET ${_sc_tgt})
        list(APPEND _SC_INSTALL_TARGETS ${_sc_tgt})
    endif()
endforeach()

if(_SC_INSTALL_TARGETS)
    install(
        TARGETS ${_SC_INSTALL_TARGETS}
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
        BUNDLE  DESTINATION "${CMAKE_INSTALL_BINDIR}"
    )
endif()

# 4. Install Rust Clinical Data Layer Static Archive (IMPORTED target)
if(TARGET surgical_clinical)
    get_target_property(_SC_CLINICAL_IMPORTED_LIB surgical_clinical IMPORTED_LOCATION)
    if(_SC_CLINICAL_IMPORTED_LIB)
        install(
            FILES "${_SC_CLINICAL_IMPORTED_LIB}"
            DESTINATION "${CMAKE_INSTALL_LIBDIR}"
            OPTIONAL
        )
    endif()
endif()

# 5. Generate & Install CMake Package Config Metadata (SurgicalCore 1.0.0)
set(_SC_CMAKE_CONFIG_DIR "${CMAKE_CURRENT_BINARY_DIR}/cmake_pkg")
file(MAKE_DIRECTORY "${_SC_CMAKE_CONFIG_DIR}")

write_basic_package_version_file(
    "${_SC_CMAKE_CONFIG_DIR}/SurgicalCoreConfigVersion.cmake"
    VERSION 1.0.0
    COMPATIBILITY SameMajorVersion
)

file(WRITE "${_SC_CMAKE_CONFIG_DIR}/SurgicalCoreConfig.cmake" [=[
get_filename_component(_SC_PKG_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
set(SURGICAL_CORE_VERSION "1.0.0")
set(SURGICAL_CORE_INCLUDE_DIRS "${_SC_PKG_PREFIX}/include")
set(SURGICAL_CORE_LIBRARY_DIRS "${_SC_PKG_PREFIX}/lib")

if(NOT TARGET SurgicalCore::headers)
    add_library(SurgicalCore::headers INTERFACE IMPORTED)
    set_target_properties(SurgicalCore::headers PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${_SC_PKG_PREFIX}/include"
    )
endif()
]=])

install(
    FILES
        "${_SC_CMAKE_CONFIG_DIR}/SurgicalCoreConfig.cmake"
        "${_SC_CMAKE_CONFIG_DIR}/SurgicalCoreConfigVersion.cmake"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/SurgicalCore"
)
