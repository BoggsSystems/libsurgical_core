# CMakeLists.txt for Benchmark Subsystem (Phase 12)
project(SurgicalBenchmark CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(surgical_benchmark STATIC
    core/glass_to_glass_harness.cpp
    core/hil_safety_simulator.cpp
    core/procedural_simulator.cpp
)

target_include_directories(surgical_benchmark PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}/../hal/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../hal/virtual
    ${CMAKE_CURRENT_SOURCE_DIR}/../engine/oct_reconstruction/core
    ${CMAKE_CURRENT_SOURCE_DIR}/../engine/renderer/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../safety/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../cockpit/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../cockpit/services
    ${CMAKE_CURRENT_SOURCE_DIR}/../cockpit/viewmodels
    ${CMAKE_CURRENT_SOURCE_DIR}/../admin_portal/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../admin_portal/storage
    ${CMAKE_CURRENT_SOURCE_DIR}/../admin_portal/core
    ${CMAKE_CURRENT_SOURCE_DIR}/../admin_portal/server
)

target_link_libraries(surgical_benchmark PUBLIC
    surgical_cockpit
    surgical_admin_portal
    surgical_safety
    surgical_renderer
    surgical_reconstruction
    surgical_hal
)

# Standalone Benchmark CLI Executable
add_executable(surgical_benchmark_cli benchmark_cli.cpp)
target_link_libraries(surgical_benchmark_cli PRIVATE
    surgical_benchmark
    surgical_cockpit
    surgical_admin_portal
    surgical_safety
    surgical_renderer
    surgical_reconstruction
    surgical_hal
)
