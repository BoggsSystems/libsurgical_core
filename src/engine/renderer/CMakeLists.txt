cmake_minimum_required(VERSION 3.20)

add_library(surgical_renderer STATIC
    core/pseudocolor_shader.cpp
    core/async_timeline_sync.cpp
    core/svo_raymarcher.cpp
    core/cpu_renderer.cpp
    core/vulkan_renderer.cpp
    renderer_factory.cpp
)

target_include_directories(surgical_renderer PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../oct_reconstruction/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ai/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ai/core
)

target_link_libraries(surgical_renderer PUBLIC
    surgical_reconstruction
    surgical_ai
)

if(OpenMP_CXX_FOUND)
    target_link_libraries(surgical_renderer PUBLIC OpenMP::OpenMP_CXX)
endif()
