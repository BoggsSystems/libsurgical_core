cmake_minimum_required(VERSION 3.20)

add_library(surgical_registration STATIC
    core/stereo_triangulator.cpp
    core/camera_calibrator.cpp
    core/optical_marker_detector.cpp
    core/hand_eye_calibrator.cpp
    core/rigid_matrix_solver.cpp
    core/biomechanical_deformation_solver.cpp
    core/coordinate_transformer.cpp
    core/spatial_registration_engine.cpp
    registration_factory.cpp
)

target_include_directories(surgical_registration PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../hal/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ai/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../oct_reconstruction/include
)

target_link_libraries(surgical_registration PUBLIC
    surgical_hal
    surgical_ai
    surgical_reconstruction
)
