# CMakeLists.txt for AI 3D Margin Segmentation Engine
project(SurgicalAI CXX)

set(AI_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)
set(AI_CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/core)

if(APPLE AND EXISTS "/opt/homebrew/opt/openssl")
    list(PREPEND CMAKE_PREFIX_PATH "/opt/homebrew/opt/openssl")
endif()
find_package(OpenSSL REQUIRED)

set(AI_SOURCES
    ${AI_CORE_DIR}/cellular_discriminator.cpp
    ${AI_CORE_DIR}/margin_mesh_extractor.cpp
    ${AI_CORE_DIR}/depth_profiler.cpp
    ${AI_CORE_DIR}/cpu_inference_engine.cpp
    ${AI_CORE_DIR}/marching_cubes.cpp
    ${AI_CORE_DIR}/sliding_window_blender.cpp
    ${AI_CORE_DIR}/margin_clearance_calculator.cpp
    ${AI_CORE_DIR}/tensorrt_inference_engine.cpp
    ${AI_CORE_DIR}/streaming_volume_buffer.cpp
    ${AI_CORE_DIR}/streaming_margin_broadcaster.cpp
    ${AI_CORE_DIR}/streaming_inference_orchestrator.cpp
    ${AI_CORE_DIR}/streaming_ai_pipeline.cpp
    ${AI_CORE_DIR}/onnx_inference_engine.cpp
    ${AI_CORE_DIR}/onnx_container_guard.cpp
    ai_factory.cpp
)

set(AI_HEADERS
    ${AI_INCLUDE_DIR}/segmentation_types.hpp
    ${AI_INCLUDE_DIR}/model_config.hpp
    ${AI_INCLUDE_DIR}/segmentation_interface.hpp
    ${AI_INCLUDE_DIR}/streaming_ai_pipeline.hpp
    ${AI_INCLUDE_DIR}/onnx_container_guard.hpp
    ${AI_CORE_DIR}/cellular_discriminator.hpp
    ${AI_CORE_DIR}/margin_mesh_extractor.hpp
    ${AI_CORE_DIR}/depth_profiler.hpp
    ${AI_CORE_DIR}/cpu_inference_engine.hpp
    ${AI_CORE_DIR}/marching_cubes.hpp
    ${AI_CORE_DIR}/sliding_window_blender.hpp
    ${AI_CORE_DIR}/margin_clearance_calculator.hpp
    ${AI_CORE_DIR}/tensorrt_inference_engine.hpp
    ${AI_CORE_DIR}/onnx_inference_engine.hpp
    ${AI_CORE_DIR}/streaming_volume_buffer.hpp
    ${AI_CORE_DIR}/streaming_margin_broadcaster.hpp
    ${AI_CORE_DIR}/streaming_inference_orchestrator.hpp
    ai_factory.hpp
)

add_library(surgical_ai STATIC ${AI_SOURCES} ${AI_HEADERS})
target_include_directories(surgical_ai PUBLIC 
    ${AI_INCLUDE_DIR}
    ${AI_CORE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SURGICAL_CORE_ROOT_DIR}/src/engine/oct_reconstruction/include
)

target_link_libraries(surgical_ai PUBLIC surgical_reconstruction OpenSSL::Crypto)
target_compile_definitions(surgical_ai PRIVATE SURGICAL_CORE_ROOT_DIR_STR="${SURGICAL_CORE_ROOT_DIR}")

if(OpenMP_CXX_FOUND)
    target_link_libraries(surgical_ai PUBLIC OpenMP::OpenMP_CXX)
endif()

# Detect native ONNX Runtime C++ SDK if installed
find_path(ONNXRUNTIME_INCLUDE_DIR NAMES onnxruntime_cxx_api.h
    PATHS
    /opt/homebrew/opt/onnxruntime/include/onnxruntime
    /opt/homebrew/include/onnxruntime
    /usr/include/onnxruntime
    /usr/local/include/onnxruntime
)

find_library(ONNXRUNTIME_LIB NAMES onnxruntime.1.23.1 onnxruntime
    PATHS
    /Library/Frameworks/Python.framework/Versions/3.12/lib/python3.12/site-packages/onnxruntime/capi
    /opt/homebrew/opt/onnxruntime/lib
    /opt/homebrew/lib
    /usr/lib
    /usr/local/lib
    NO_DEFAULT_PATH
)
if(NOT ONNXRUNTIME_LIB)
    find_library(ONNXRUNTIME_LIB NAMES onnxruntime)
endif()

if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIB)
    message(STATUS "ONNX Runtime C++ found: ${ONNXRUNTIME_LIB}")
    target_compile_definitions(surgical_ai PUBLIC SURGICAL_CORE_HAS_ONNXRUNTIME=1)
    target_include_directories(surgical_ai PUBLIC ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(surgical_ai PUBLIC ${ONNXRUNTIME_LIB})
else()
    message(STATUS "ONNX Runtime C++ not found. Using high-performance SIMD execution.")
endif()

# Detect NVIDIA CUDA Toolkit and TensorRT C++ SDK
find_package(CUDAToolkit QUIET)
find_path(TENSORRT_INCLUDE_DIR NAMES NvInfer.h
    PATHS
    /usr/include/x86_64-linux-gnu
    /usr/local/cuda/include
    /opt/tensorrt/include
    /usr/include
    /usr/local/include
)
find_library(TENSORRT_LIB NAMES nvinfer
    PATHS
    /usr/lib/x86_64-linux-gnu
    /usr/local/cuda/lib64
    /opt/tensorrt/lib
    /usr/lib
    /usr/local/lib
)

if(CUDAToolkit_FOUND AND TENSORRT_INCLUDE_DIR AND TENSORRT_LIB)
    message(STATUS "NVIDIA TensorRT found: ${TENSORRT_LIB}")
    target_compile_definitions(surgical_ai PUBLIC SURGICAL_CORE_ENABLE_TENSORRT=1)
    target_include_directories(surgical_ai PUBLIC ${TENSORRT_INCLUDE_DIR})
    target_link_libraries(surgical_ai PUBLIC ${TENSORRT_LIB} CUDA::cudart)
else()
    message(STATUS "NVIDIA TensorRT not detected. Compiling in portable CPU simulation mode.")
endif()
