cmake_minimum_required(VERSION 3.20)
project(SurgicalCore VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

# Compiler optimization flags
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    add_compile_options(
        $<$<COMPILE_LANGUAGE:CXX>:-Wall>
        $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
        $<$<COMPILE_LANGUAGE:CXX>:-Wpedantic>
        $<$<COMPILE_LANGUAGE:CXX>:-O3>
        $<$<COMPILE_LANGUAGE:CUDA>:-O3>
    )
endif()

# Suppress Apple ld64 duplicate static archive noise from transitive PUBLIC link graphs
if(APPLE)
    include(CheckLinkerFlag)
    check_linker_flag(CXX "-Wl,-no_warn_duplicate_libraries" SC_HAS_NO_WARN_DUP_LIBS)
    if(SC_HAS_NO_WARN_DUP_LIBS)
        add_link_options(-Wl,-no_warn_duplicate_libraries)
    endif()
endif()

# Qt 6 path configuration for Homebrew Apple Silicon
if(EXISTS "/opt/homebrew/opt/qt")
    list(PREPEND CMAKE_PREFIX_PATH "/opt/homebrew/opt/qt")
endif()

# Find OpenMP for multithreaded simulation
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    message(STATUS "OpenMP found. Parallel simulation enabled.")
else()
    message(STATUS "OpenMP not found. Compiling in serial fallback mode.")
endif()

set(SURGICAL_CORE_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR})
option(BUILD_TESTING "Build the testing tree" ${PROJECT_IS_TOP_LEVEL})
option(SURGICAL_CORE_BUILD_TESTS "Build SurgicalCore unit tests" ${PROJECT_IS_TOP_LEVEL})
option(SURGICAL_CORE_PRODUCTION_RELEASE "Hardened IEC 62304 Class-C production silicon release (omits all test/tamper hooks)" OFF)
option(SURGICAL_CORE_ENABLE_TEST_HOOKS "Enable fault/tamper injection test hooks (disable for production silicon release)" OFF)
option(SURGICAL_CORE_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

if(SURGICAL_CORE_ENABLE_SANITIZERS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        message(STATUS "SurgicalCore sanitizers: ENABLED (-fsanitize=address,undefined)")
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined)
    else()
        message(WARNING "SURGICAL_CORE_ENABLE_SANITIZERS requested on unsupported compiler ${CMAKE_CXX_COMPILER_ID}")
    endif()
endif()

if(NOT SURGICAL_CORE_PRODUCTION_RELEASE AND ((BUILD_TESTING AND SURGICAL_CORE_BUILD_TESTS) OR SURGICAL_CORE_ENABLE_TEST_HOOKS))
    add_compile_definitions(SURGICAL_CORE_TEST_HOOKS=1)
    message(STATUS "SurgicalCore test/tamper audit hooks: ENABLED (SURGICAL_CORE_TEST_HOOKS=1)")
else()
    message(STATUS "SurgicalCore test/tamper audit hooks: DISABLED (production clean binary)")
endif()

# Include directories
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/protos
)

# Subdirectories
add_subdirectory(protos)
add_subdirectory(src/hal)
add_subdirectory(src/engine/oct_reconstruction)
add_subdirectory(src/ai)
add_subdirectory(src/engine/renderer)
add_subdirectory(src/engine/registration)
add_subdirectory(src/engine/ablation)
add_subdirectory(src/engine/robotics)
add_subdirectory(src/safety)
add_subdirectory(src/clinical_core)
add_subdirectory(src/cockpit)
add_subdirectory(src/admin_portal)
add_subdirectory(src/benchmark)
add_subdirectory(src/appliance_daemon)
if(TARGET surgical_cockpit_gui)
    target_link_libraries(surgical_cockpit_gui PRIVATE surgical_appliance_daemon_lib)
endif()
add_subdirectory(src/c_api)
add_subdirectory(src/security/pkcs11)
if(BUILD_TESTING AND SURGICAL_CORE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/SurgicalCoreInstall.cmake)
