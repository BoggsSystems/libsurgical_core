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
    ${CMAKE_CURRENT_SOURCE_DIR}/tensorrt/core/tensorrt_inference_backend.cpp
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
    ${CMAKE_CURRENT_SOURCE_DIR}/tensorrt/include/tensorrt_inference_backend.hpp
    ai_factory.hpp
)

add_library(surgical_ai STATIC ${AI_SOURCES} ${AI_HEADERS})
target_include_directories(surgical_ai PUBLIC 
    ${AI_INCLUDE_DIR}
    ${AI_CORE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/tensorrt/include
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SURGICAL_CORE_ROOT_DIR}/src/engine/oct_reconstruction/include
)

target_link_libraries(surgical_ai PUBLIC surgical_reconstruction OpenSSL::Crypto)
target_compile_definitions(surgical_ai PRIVATE SURGICAL_CORE_ROOT_DIR_STR="${SURGICAL_CORE_ROOT_DIR}")

if(OpenMP_CXX_FOUND)
    target_link_libraries(surgical_ai PUBLIC OpenMP::OpenMP_CXX)
endif()

# Detect native ONNX Runtime C++ SDK (prefix-matched across ONNXRUNTIME_ROOT, Homebrew, JetPack/Linux, with dynamic Python wheel fallback)
set(_ORT_CANDIDATE_PREFIXES "")
if(DEFINED ONNXRUNTIME_ROOT AND NOT "${ONNXRUNTIME_ROOT}" STREQUAL "")
    list(APPEND _ORT_CANDIDATE_PREFIXES "${ONNXRUNTIME_ROOT}")
endif()
if(DEFINED ENV{ONNXRUNTIME_ROOT} AND NOT "$ENV{ONNXRUNTIME_ROOT}" STREQUAL "")
    list(APPEND _ORT_CANDIDATE_PREFIXES "$ENV{ONNXRUNTIME_ROOT}")
endif()
list(APPEND _ORT_CANDIDATE_PREFIXES
    "/opt/homebrew/opt/onnxruntime"
    "/usr/local/opt/onnxruntime"
    "/opt/homebrew"
    "/usr/local"
    "/usr"
)

# Helper: verify candidate shared library can be loaded by the host dynamic linker (catches broken Homebrew transitive SONAMEs such as libprotobuf upgrades)
find_package(Python3 COMPONENTS Interpreter QUIET)
function(_sc_verify_ort_lib_loadable _cand_lib _out_ok)
    if(NOT _cand_lib OR NOT EXISTS "${_cand_lib}")
        set(${_out_ok} FALSE PARENT_SCOPE)
        return()
    endif()
    if(CMAKE_CROSSCOMPILING OR NOT Python3_Interpreter_FOUND)
        set(${_out_ok} TRUE PARENT_SCOPE)
        return()
    endif()
    execute_process(
        COMMAND "${Python3_EXECUTABLE}" -c "import ctypes, sys; ctypes.CDLL(sys.argv[1])" "${_cand_lib}"
        RESULT_VARIABLE _dl_rc
        OUTPUT_QUIET
        ERROR_QUIET
    )
    if(_dl_rc EQUAL 0)
        set(${_out_ok} TRUE PARENT_SCOPE)
    else()
        message(STATUS "Skipping non-loadable ONNX Runtime library ${_cand_lib} (broken transitive shared library dependency)")
        set(${_out_ok} FALSE PARENT_SCOPE)
    endif()
endfunction()

# If a cached ONNXRUNTIME_LIB is no longer loadable, invalidate it so discovery re-runs cleanly
if(DEFINED ONNXRUNTIME_LIB AND ONNXRUNTIME_LIB)
    _sc_verify_ort_lib_loadable("${ONNXRUNTIME_LIB}" _CACHED_ORT_OK)
    if(NOT _CACHED_ORT_OK)
        unset(ONNXRUNTIME_LIB CACHE)
    endif()
endif()

# First attempt strict prefix-matched resolution so headers and shared library share the exact prefix
foreach(_ort_prefix IN LISTS _ORT_CANDIDATE_PREFIXES)
    if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIB)
        find_path(_ORT_PREFIX_INC NAMES onnxruntime_cxx_api.h
            PATHS
                "${_ort_prefix}/include/onnxruntime"
                "${_ort_prefix}/include/onnxruntime/core/session"
                "${_ort_prefix}/include/aarch64-linux-gnu/onnxruntime"
                "${_ort_prefix}/include/aarch64-linux-gnu"
                "${_ort_prefix}/include/x86_64-linux-gnu/onnxruntime"
                "${_ort_prefix}/include/x86_64-linux-gnu"
                "${_ort_prefix}/include"
            NO_DEFAULT_PATH
        )
        find_library(_ORT_PREFIX_LIB NAMES onnxruntime
            PATHS
                "${_ort_prefix}/lib"
                "${_ort_prefix}/lib64"
                "${_ort_prefix}/lib/aarch64-linux-gnu"
                "${_ort_prefix}/lib/x86_64-linux-gnu"
            NO_DEFAULT_PATH
        )
        if(_ORT_PREFIX_INC AND _ORT_PREFIX_LIB)
            _sc_verify_ort_lib_loadable("${_ORT_PREFIX_LIB}" _PREFIX_LIB_OK)
            if(_PREFIX_LIB_OK)
                set(ONNXRUNTIME_INCLUDE_DIR "${_ORT_PREFIX_INC}" CACHE PATH "ONNX Runtime C++ include directory" FORCE)
                set(ONNXRUNTIME_LIB "${_ORT_PREFIX_LIB}" CACHE FILEPATH "ONNX Runtime C++ library" FORCE)
            elseif(NOT ONNXRUNTIME_INCLUDE_DIR)
                set(ONNXRUNTIME_INCLUDE_DIR "${_ORT_PREFIX_INC}" CACHE PATH "ONNX Runtime C++ include directory" FORCE)
            endif()
        endif()
        unset(_ORT_PREFIX_INC CACHE)
        unset(_ORT_PREFIX_LIB CACHE)
    endif()
endforeach()

# General system/JetPack search if not matched from a single prefix
if(NOT ONNXRUNTIME_INCLUDE_DIR)
    find_path(ONNXRUNTIME_INCLUDE_DIR NAMES onnxruntime_cxx_api.h
        PATHS
            ${ONNXRUNTIME_ROOT}/include/onnxruntime
            ${ONNXRUNTIME_ROOT}/include
            $ENV{ONNXRUNTIME_ROOT}/include/onnxruntime
            $ENV{ONNXRUNTIME_ROOT}/include
            /opt/homebrew/opt/onnxruntime/include/onnxruntime
            /usr/local/opt/onnxruntime/include/onnxruntime
            /opt/homebrew/include/onnxruntime
            /usr/include/aarch64-linux-gnu/onnxruntime
            /usr/include/aarch64-linux-gnu
            /usr/include/x86_64-linux-gnu/onnxruntime
            /usr/include/x86_64-linux-gnu
            /usr/local/include/onnxruntime
            /usr/local/include
            /usr/include/onnxruntime
            /usr/include
    )
endif()

if(NOT ONNXRUNTIME_LIB)
    find_library(_ORT_SYS_LIB NAMES onnxruntime
        PATHS
            ${ONNXRUNTIME_ROOT}/lib
            ${ONNXRUNTIME_ROOT}/lib64
            $ENV{ONNXRUNTIME_ROOT}/lib
            $ENV{ONNXRUNTIME_ROOT}/lib64
            /opt/homebrew/opt/onnxruntime/lib
            /usr/local/opt/onnxruntime/lib
            /opt/homebrew/lib
            /usr/lib/aarch64-linux-gnu
            /usr/lib/x86_64-linux-gnu
            /usr/local/lib
            /usr/lib
    )
    if(_ORT_SYS_LIB)
        _sc_verify_ort_lib_loadable("${_ORT_SYS_LIB}" _SYS_ORT_OK)
        if(_SYS_ORT_OK)
            set(ONNXRUNTIME_LIB "${_ORT_SYS_LIB}" CACHE FILEPATH "ONNX Runtime C++ library" FORCE)
        endif()
    endif()
    unset(_ORT_SYS_LIB CACHE)
endif()

# Dynamic Python onnxruntime/capi fallback ONLY if system/Homebrew libonnxruntime is absent or unloadable
if(NOT ONNXRUNTIME_LIB)
    set(_SC_PY_CANDIDATES "")
    if(DEFINED ENV{PATH})
        string(REPLACE ":" ";" _SC_ENV_PATH_DIRS "$ENV{PATH}")
        foreach(_pdir IN LISTS _SC_ENV_PATH_DIRS)
            if(EXISTS "${_pdir}/python3" AND NOT IS_DIRECTORY "${_pdir}/python3")
                list(APPEND _SC_PY_CANDIDATES "${_pdir}/python3")
            endif()
        endforeach()
    endif()
    if(Python3_Interpreter_FOUND)
        list(APPEND _SC_PY_CANDIDATES "${Python3_EXECUTABLE}")
    endif()
    list(REMOVE_DUPLICATES _SC_PY_CANDIDATES)

    foreach(_py_bin IN LISTS _SC_PY_CANDIDATES)
        if(NOT ONNXRUNTIME_LIB)
            execute_process(
                COMMAND "${_py_bin}" -c "import onnxruntime, os; print(os.path.join(os.path.dirname(onnxruntime.__file__), 'capi'))"
                RESULT_VARIABLE _ORT_PY_RES
                OUTPUT_VARIABLE _ORT_PY_CAPI_DIR
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET
            )
            if(_ORT_PY_RES EQUAL 0 AND EXISTS "${_ORT_PY_CAPI_DIR}")
                file(GLOB _ORT_PY_LIBS
                    "${_ORT_PY_CAPI_DIR}/libonnxruntime*.dylib"
                    "${_ORT_PY_CAPI_DIR}/libonnxruntime.so*"
                )
                foreach(_py_cand IN LISTS _ORT_PY_LIBS)
                    _sc_verify_ort_lib_loadable("${_py_cand}" _PY_CAND_OK)
                    if(_PY_CAND_OK)
                        set(ONNXRUNTIME_LIB "${_py_cand}" CACHE FILEPATH "ONNX Runtime library (dynamic Python capi fallback)" FORCE)
                        break()
                    endif()
                endforeach()
            endif()
        endif()
    endforeach()
endif()

if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIB)
    message(STATUS "ONNX Runtime C++ found: ${ONNXRUNTIME_LIB} (headers: ${ONNXRUNTIME_INCLUDE_DIR})")
    target_compile_definitions(surgical_ai PUBLIC SURGICAL_CORE_HAS_ONNXRUNTIME=1)
    target_include_directories(surgical_ai PUBLIC ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(surgical_ai PUBLIC ${ONNXRUNTIME_LIB})
else()
    message(STATUS "ONNX Runtime C++ not found. Using high-performance SIMD execution.")
endif()

# Detect NVIDIA CUDA Toolkit and TensorRT C++ SDK (x86_64 & Jetson Orin JetPack aarch64)
option(SC_ENABLE_TENSORRT "Enable NVIDIA TensorRT / CUDA Graph zero-copy backend (Jetson Orin SM87)" OFF)
find_package(CUDAToolkit QUIET)
find_path(TENSORRT_INCLUDE_DIR NAMES NvInfer.h
    PATHS
        ${TENSORRT_ROOT}/include
        $ENV{TENSORRT_ROOT}/include
        /usr/include/aarch64-linux-gnu
        /usr/include/x86_64-linux-gnu
        /usr/local/cuda/include
        /opt/tensorrt/include
        /usr/include
        /usr/local/include
)
find_path(NVONNXPARSER_INCLUDE_DIR NAMES NvOnnxParser.h
    PATHS
        ${TENSORRT_ROOT}/include
        $ENV{TENSORRT_ROOT}/include
        /usr/include/aarch64-linux-gnu
        /usr/include/x86_64-linux-gnu
        /usr/local/cuda/include
        /opt/tensorrt/include
        /usr/include
        /usr/local/include
)
find_library(TENSORRT_LIB NAMES nvinfer
    PATHS
        ${TENSORRT_ROOT}/lib
        ${TENSORRT_ROOT}/lib64
        $ENV{TENSORRT_ROOT}/lib
        $ENV{TENSORRT_ROOT}/lib64
        /usr/lib/aarch64-linux-gnu
        /usr/lib/x86_64-linux-gnu
        /usr/local/cuda/lib64
        /opt/tensorrt/lib
        /usr/lib
        /usr/local/lib
)
find_library(NVONNXPARSER_LIB NAMES nvonnxparser
    PATHS
        ${TENSORRT_ROOT}/lib
        ${TENSORRT_ROOT}/lib64
        $ENV{TENSORRT_ROOT}/lib
        $ENV{TENSORRT_ROOT}/lib64
        /usr/lib/aarch64-linux-gnu
        /usr/lib/x86_64-linux-gnu
        /usr/local/cuda/lib64
        /opt/tensorrt/lib
        /usr/lib
        /usr/local/lib
)

if(CUDAToolkit_FOUND AND TENSORRT_INCLUDE_DIR AND TENSORRT_LIB)
    message(STATUS "NVIDIA TensorRT found: ${TENSORRT_LIB}")
    target_compile_definitions(surgical_ai PUBLIC SURGICAL_CORE_ENABLE_TENSORRT=1 SC_ENABLE_TENSORRT=1)
    target_include_directories(surgical_ai PUBLIC ${TENSORRT_INCLUDE_DIR})
    target_link_libraries(surgical_ai PUBLIC ${TENSORRT_LIB} CUDA::cudart)
    if(NVONNXPARSER_INCLUDE_DIR AND NVONNXPARSER_LIB)
        message(STATUS "NVIDIA TensorRT ONNX Parser found: ${NVONNXPARSER_LIB}")
        target_compile_definitions(surgical_ai PUBLIC SURGICAL_CORE_HAS_NVONNXPARSER=1)
        target_include_directories(surgical_ai PUBLIC ${NVONNXPARSER_INCLUDE_DIR})
        target_link_libraries(surgical_ai PUBLIC ${NVONNXPARSER_LIB})
    endif()
else()
    if(SC_ENABLE_TENSORRT)
        message(WARNING "SC_ENABLE_TENSORRT=ON requested, but CUDA Toolkit / NvInfer not found; falling back to portable CPU mode.")
    endif()
    message(STATUS "NVIDIA TensorRT not detected. Compiling in portable CPU simulation mode.")
endif()
