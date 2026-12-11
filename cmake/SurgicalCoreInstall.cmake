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
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/physical_sensor_drivers.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/telemetry_sink_interface.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/hal_driver_registry.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/actuator_driver_interface.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/fpga_bus_interface.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/lockfree_ring_buffer.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/sensor_multiplexer_ring.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/multimodal_sensor_twins.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/multimodal_actuator_drivers.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual/virtual_fpga_bus.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/ai/include/onnx_container_guard.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/safety/include/blackbox_524b_recorder.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/safety/include/realtime_thread_guard.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/benchmark/include/procedure_profile_runner.hpp"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/surgical_core/detail"
)

install(
    FILES
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/lab_adapters/openigtlink_driver.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/lab_adapters/openigtlink_simulator.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/lab_adapters/thorlabs_oct_driver.hpp"
        "${SURGICAL_CORE_ROOT_DIR}/src/hal/include/lab_adapters/verasonics_us_driver.hpp"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/surgical_core/detail/lab_adapters"
)

# 3. Install Static Libraries & Executables / Bundles
set(_SC_CANDIDATE_TARGETS
    surgical_hal
    surgical_registration
    surgical_robotics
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

# 3b. Install ABI-Stable C99/C11 OEM Partner SDK Libraries (Shared + Static) when present
if(TARGET surgical_core_c_shared)
    install(
        TARGETS surgical_core_c_shared
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
        PUBLIC_HEADER DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/surgical_core/c_api"
    )
endif()

if(TARGET surgical_core_c_static)
    install(
        TARGETS surgical_core_c_static
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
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
get_filename_component(_SC_CMAKE_DIR "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)
get_filename_component(_SC_LIBDIR "${_SC_CMAKE_DIR}/../.." ABSOLUTE)
get_filename_component(_SC_PKG_PREFIX "${_SC_LIBDIR}/.." ABSOLUTE)

set(SURGICAL_CORE_FOUND TRUE)
set(SurgicalCore_FOUND TRUE)
set(SURGICAL_CORE_VERSION "1.0.0")
set(SURGICAL_CORE_INCLUDE_DIRS "${_SC_PKG_PREFIX}/include")
set(SURGICAL_CORE_LIBRARY_DIRS "${_SC_LIBDIR}")

if(NOT TARGET SurgicalCore::headers)
    add_library(SurgicalCore::headers INTERFACE IMPORTED)
    set_target_properties(SurgicalCore::headers PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${_SC_PKG_PREFIX}/include"
    )
endif()

# Locate installed ABI-stable C99/C11 OEM shared library (libsurgical_core_c.{dylib,so,dll})
set(_SC_C_SHARED_CANDIDATES
    "${_SC_LIBDIR}/${CMAKE_SHARED_LIBRARY_PREFIX}surgical_core_c${CMAKE_SHARED_LIBRARY_SUFFIX}"
    "${_SC_LIBDIR}/libsurgical_core_c.dylib"
    "${_SC_LIBDIR}/libsurgical_core_c.so"
    "${_SC_PKG_PREFIX}/bin/surgical_core_c.dll"
)
set(_SC_C_SHARED_FOUND "")
foreach(_sc_cand IN LISTS _SC_C_SHARED_CANDIDATES)
    if(EXISTS "${_sc_cand}")
        set(_SC_C_SHARED_FOUND "${_sc_cand}")
        break()
    endif()
endforeach()

if(_SC_C_SHARED_FOUND AND NOT TARGET SurgicalCore::c_sdk)
    add_library(SurgicalCore::c_sdk SHARED IMPORTED)
    set_target_properties(SurgicalCore::c_sdk PROPERTIES
        IMPORTED_LOCATION "${_SC_C_SHARED_FOUND}"
        INTERFACE_INCLUDE_DIRECTORIES "${_SC_PKG_PREFIX}/include"
    )
    if(WIN32 AND EXISTS "${_SC_LIBDIR}/surgical_core_c.lib")
        set_target_properties(SurgicalCore::c_sdk PROPERTIES
            IMPORTED_IMPLIB "${_SC_LIBDIR}/surgical_core_c.lib"
        )
    endif()
    set(SURGICAL_CORE_C_LIBRARY "${_SC_C_SHARED_FOUND}")
endif()

# Locate installed static C99/C11 OEM archive (libsurgical_core_c.a)
set(_SC_C_STATIC_CANDIDATES
    "${_SC_LIBDIR}/${CMAKE_STATIC_LIBRARY_PREFIX}surgical_core_c${CMAKE_STATIC_LIBRARY_SUFFIX}"
    "${_SC_LIBDIR}/libsurgical_core_c.a"
    "${_SC_LIBDIR}/surgical_core_c_static.lib"
)
foreach(_sc_static_cand IN LISTS _SC_C_STATIC_CANDIDATES)
    if(EXISTS "${_sc_static_cand}" AND NOT TARGET SurgicalCore::c_sdk_static)
        add_library(SurgicalCore::c_sdk_static STATIC IMPORTED)
        set_target_properties(SurgicalCore::c_sdk_static PROPERTIES
            IMPORTED_LOCATION "${_sc_static_cand}"
            INTERFACE_INCLUDE_DIRECTORIES "${_SC_PKG_PREFIX}/include"
        )
        break()
    endif()
endforeach()
]=])

install(
    FILES
        "${_SC_CMAKE_CONFIG_DIR}/SurgicalCoreConfig.cmake"
        "${_SC_CMAKE_CONFIG_DIR}/SurgicalCoreConfigVersion.cmake"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/SurgicalCore"
)
