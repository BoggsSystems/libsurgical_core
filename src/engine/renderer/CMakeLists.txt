cmake_minimum_required(VERSION 3.20)

if(APPLE)
    foreach(_vk_hint IN ITEMS
        "/opt/homebrew/opt/vulkan-headers"
        "/opt/homebrew/opt/vulkan-loader"
        "/opt/homebrew/opt/molten-vk"
        "/usr/local/opt/vulkan-headers"
        "/usr/local/opt/vulkan-loader"
    )
        if(EXISTS "${_vk_hint}")
            list(PREPEND CMAKE_PREFIX_PATH "${_vk_hint}")
        endif()
    endforeach()
    if(NOT Vulkan_INCLUDE_DIR AND EXISTS "/opt/homebrew/opt/vulkan-headers/include")
        set(Vulkan_INCLUDE_DIR "/opt/homebrew/opt/vulkan-headers/include")
    endif()
    if(NOT Vulkan_LIBRARY AND EXISTS "/opt/homebrew/opt/vulkan-loader/lib/libvulkan.dylib")
        set(Vulkan_LIBRARY "/opt/homebrew/opt/vulkan-loader/lib/libvulkan.dylib")
    endif()
endif()

find_package(Vulkan QUIET)
find_program(SC_GLSLC_EXECUTABLE
    NAMES glslc
    HINTS ${Vulkan_GLSLC_EXECUTABLE} /opt/homebrew/bin /usr/local/bin /usr/bin
)
find_program(SC_GLSLANG_VALIDATOR_EXECUTABLE
    NAMES glslangValidator
    HINTS /opt/homebrew/bin /usr/local/bin /usr/bin
)
find_package(Python3 COMPONENTS Interpreter QUIET)

set(SC_VULKAN_COMPUTE_ENABLED OFF)
if(Vulkan_FOUND AND (SC_GLSLC_EXECUTABLE OR SC_GLSLANG_VALIDATOR_EXECUTABLE) AND Python3_Interpreter_FOUND)
    set(SC_VULKAN_COMPUTE_ENABLED ON)
endif()

set(SC_RENDERER_SHADER_OUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/shaders")
set(SC_RENDERER_GEN_SHADER_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated_shaders")
set(SC_VOLUME_RAYMARCH_SPV "${SC_RENDERER_SHADER_OUT_DIR}/volume_raymarch.comp.spv")
set(SC_MARCHING_CUBES_SPV "${SC_RENDERER_SHADER_OUT_DIR}/marching_cubes.comp.spv")
set(SC_VOLUME_RAYMARCH_HPP "${SC_RENDERER_GEN_SHADER_DIR}/volume_raymarch_spv.hpp")
set(SC_MARCHING_CUBES_HPP "${SC_RENDERER_GEN_SHADER_DIR}/marching_cubes_spv.hpp")

if(SC_VULKAN_COMPUTE_ENABLED)
    file(MAKE_DIRECTORY "${SC_RENDERER_SHADER_OUT_DIR}" "${SC_RENDERER_GEN_SHADER_DIR}")

    function(sc_compile_spirv_compute COMP_SRC SPV_OUT HPP_OUT SYMBOL_NAME)
        if(SC_GLSLC_EXECUTABLE)
            set(_compile_cmd "${SC_GLSLC_EXECUTABLE}" --target-env=vulkan1.3 -O "${COMP_SRC}" -o "${SPV_OUT}")
        else()
            set(_compile_cmd "${SC_GLSLANG_VALIDATOR_EXECUTABLE}" -V --target-env vulkan1.3 "${COMP_SRC}" -o "${SPV_OUT}")
        endif()

        add_custom_command(
            OUTPUT "${SPV_OUT}" "${HPP_OUT}"
            COMMAND ${CMAKE_COMMAND} -E make_directory "${SC_RENDERER_SHADER_OUT_DIR}" "${SC_RENDERER_GEN_SHADER_DIR}"
            COMMAND ${_compile_cmd}
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/shaders/embed_spv.py"
                    "${SPV_OUT}" "${HPP_OUT}" "${SYMBOL_NAME}"
            DEPENDS "${COMP_SRC}" "${CMAKE_CURRENT_SOURCE_DIR}/shaders/embed_spv.py"
            COMMENT "Compiling Vulkan 1.3 SPIR-V shader ${COMP_SRC} -> ${SPV_OUT}"
            VERBATIM
        )
    endfunction()

    sc_compile_spirv_compute(
        "${CMAKE_CURRENT_SOURCE_DIR}/shaders/volume_raymarch.comp"
        "${SC_VOLUME_RAYMARCH_SPV}"
        "${SC_VOLUME_RAYMARCH_HPP}"
        "kVolumeRaymarchSpv"
    )
    sc_compile_spirv_compute(
        "${CMAKE_CURRENT_SOURCE_DIR}/shaders/marching_cubes.comp"
        "${SC_MARCHING_CUBES_SPV}"
        "${SC_MARCHING_CUBES_HPP}"
        "kMarchingCubesSpv"
    )

    add_custom_target(surgical_renderer_shaders DEPENDS
        "${SC_VOLUME_RAYMARCH_SPV}"
        "${SC_VOLUME_RAYMARCH_HPP}"
        "${SC_MARCHING_CUBES_SPV}"
        "${SC_MARCHING_CUBES_HPP}"
    )
endif()

add_library(surgical_renderer STATIC
    core/pseudocolor_shader.cpp
    core/async_timeline_sync.cpp
    core/svo_raymarcher.cpp
    core/cpu_renderer.cpp
    core/vulkan_renderer.cpp
    renderer_factory.cpp
)

if(SC_VULKAN_COMPUTE_ENABLED)
    message(STATUS "Vulkan 1.3 Compute enabled: ${Vulkan_LIBRARIES} (glslc=${SC_GLSLC_EXECUTABLE})")
    add_dependencies(surgical_renderer surgical_renderer_shaders)
    target_sources(surgical_renderer PRIVATE
        "${SC_VOLUME_RAYMARCH_HPP}"
        "${SC_MARCHING_CUBES_HPP}"
    )
    target_include_directories(surgical_renderer PUBLIC
        "${SC_RENDERER_GEN_SHADER_DIR}"
    )
    target_compile_definitions(surgical_renderer PUBLIC
        SURGICAL_CORE_NATIVE_VULKAN_LINKED=1
        SURGICAL_RENDERER_SPV_DIR="${SC_RENDERER_SHADER_OUT_DIR}"
    )
    target_link_libraries(surgical_renderer PUBLIC
        Vulkan::Vulkan
    )
else()
    message(STATUS "Vulkan 1.3 SDK or SPIR-V compiler not found; using Metal/CPU-SIMD fallback.")
endif()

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
