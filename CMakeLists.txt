cmake_minimum_required(VERSION 3.20)
project(SurgicalCore VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Compiler optimization flags
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    add_compile_options(-Wall -Wextra -Wpedantic -O3)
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

# Include directories
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/protos
)

# Subdirectories
enable_testing()
add_subdirectory(protos)
add_subdirectory(src/hal)
add_subdirectory(src/engine/oct_reconstruction)
add_subdirectory(src/ai)
add_subdirectory(src/engine/renderer)
add_subdirectory(src/engine/registration)
add_subdirectory(src/engine/ablation)
add_subdirectory(src/safety)
add_subdirectory(src/clinical_core)
add_subdirectory(src/cockpit)
add_subdirectory(src/admin_portal)
add_subdirectory(src/benchmark)
add_subdirectory(tests)
