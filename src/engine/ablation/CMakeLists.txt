cmake_minimum_required(VERSION 3.20)

add_library(surgical_ablation STATIC
    core/f_theta_compensator.cpp
    core/galvo_trajectory_planner.cpp
    core/femtosecond_ablation_simulator.cpp
    core/closed_loop_controller.cpp
    ablation_factory.cpp
)

target_include_directories(surgical_ablation PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../hal/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ai/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ai/core
    ${CMAKE_CURRENT_SOURCE_DIR}/../oct_reconstruction/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../registration/include
)

target_link_libraries(surgical_ablation PUBLIC
    surgical_hal
    surgical_ai
    surgical_reconstruction
    surgical_registration
)
