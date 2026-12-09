cmake_minimum_required(VERSION 3.20)

add_library(surgical_renderer STATIC
    core/pseudocolor_shader.cpp
    core/async_timeline_sync.cpp
    core/svo_raymarcher.cpp
    core/cpu_renderer.cpp
    core/vulkan_renderer.cpp
    renderer_factory.cpp
)

if(APPLE)
    enable_language(OBJCXX)
    target_sources(surgical_renderer PRIVATE
        metal/metal_gpu_raymarcher.mm
    )
    set_source_files_properties(metal/metal_gpu_raymarcher.mm PROPERTIES
        COMPILE_FLAGS "-fobjc-arc"
    )
    target_compile_definitions(surgical_renderer PUBLIC
        SURGICAL_CORE_HAS_METAL_GPU=1
    )
    target_link_libraries(surgical_renderer PUBLIC
        "-framework Metal"
        "-framework Foundation"
    )
endif()

target_include_directories(surgical_renderer PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}/metal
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
