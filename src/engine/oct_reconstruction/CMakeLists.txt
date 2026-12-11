# CMakeLists.txt for OCT Signal Reconstruction Engine
project(SurgicalReconstruction CXX)

set(RECON_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)
set(RECON_CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/core)

set(RECON_SOURCES
    ${RECON_CORE_DIR}/fast_fourier_transform.cpp
    ${RECON_CORE_DIR}/kspace_resampler.cpp
    ${RECON_CORE_DIR}/dispersion_compensator.cpp
    ${RECON_CORE_DIR}/envelope_detector.cpp
    ${RECON_CORE_DIR}/cpu_reconstruction_engine.cpp
    ${RECON_CORE_DIR}/svo_builder.cpp
    reconstruction_factory.cpp
)

set(RECON_HEADERS
    ${RECON_INCLUDE_DIR}/reconstruction_params.hpp
    ${RECON_INCLUDE_DIR}/reconstruction_interface.hpp
    ${RECON_INCLUDE_DIR}/svo_volume.hpp
    ${RECON_CORE_DIR}/fast_fourier_transform.hpp
    ${RECON_CORE_DIR}/kspace_resampler.hpp
    ${RECON_CORE_DIR}/dispersion_compensator.hpp
    ${RECON_CORE_DIR}/envelope_detector.hpp
    ${RECON_CORE_DIR}/cpu_reconstruction_engine.hpp
    ${RECON_CORE_DIR}/cuda_reconstruction_engine.hpp
    ${RECON_CORE_DIR}/svo_builder.hpp
    reconstruction_factory.hpp
)

add_library(surgical_reconstruction STATIC ${RECON_SOURCES} ${RECON_HEADERS})

find_package(CUDAToolkit QUIET)
include(CheckLanguage)
check_language(CUDA)
if(CUDAToolkit_FOUND AND CMAKE_CUDA_COMPILER)
    if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
        set(CMAKE_CUDA_ARCHITECTURES "87;89" CACHE STRING "CUDA architectures (Orin SM87 + L4 SM89)")
    endif()
    enable_language(CUDA)
    target_sources(surgical_reconstruction PRIVATE ${RECON_CORE_DIR}/cuda_reconstruction_engine.cu)
    set_target_properties(surgical_reconstruction PROPERTIES
        CUDA_STANDARD 17
        CUDA_STANDARD_REQUIRED ON
        CUDA_ARCHITECTURES "${CMAKE_CUDA_ARCHITECTURES}"
    )
    set_source_files_properties(${RECON_CORE_DIR}/cuda_reconstruction_engine.cu PROPERTIES CUDA_STANDARD 17 CUDA_STANDARD_REQUIRED ON)
    target_compile_definitions(surgical_reconstruction PUBLIC SURGICAL_CORE_HAS_CUDA_RECON=1)
    target_link_libraries(surgical_reconstruction PUBLIC CUDA::cudart CUDA::cufft)
    message(STATUS "CUDA cuFFT OCT Reconstruction Engine: ENABLED (architectures=${CMAKE_CUDA_ARCHITECTURES})")
else()
    message(STATUS "CUDA Toolkit/nvcc not found. OCT reconstruction using CPU backend.")
endif()
target_include_directories(surgical_reconstruction PUBLIC 
    ${RECON_INCLUDE_DIR} 
    ${RECON_CORE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SURGICAL_CORE_ROOT_DIR}/src/hal/include
)

target_link_libraries(surgical_reconstruction PUBLIC surgical_hal)

if(OpenMP_CXX_FOUND)
    target_link_libraries(surgical_reconstruction PUBLIC OpenMP::OpenMP_CXX)
endif()

if(APPLE)
    target_link_libraries(surgical_reconstruction PUBLIC "-framework Accelerate")
    target_compile_definitions(surgical_reconstruction PRIVATE SURGICAL_CORE_HAS_ACCELERATE=1)
else()
    find_package(PkgConfig QUIET)
    if(PKG_CONFIG_FOUND)
        pkg_check_modules(FFTW3 QUIET fftw3f)
        if(FFTW3_FOUND)
            target_include_directories(surgical_reconstruction PRIVATE ${FFTW3_INCLUDE_DIRS})
            target_link_libraries(surgical_reconstruction PUBLIC ${FFTW3_LIBRARIES})
            target_compile_definitions(surgical_reconstruction PRIVATE SURGICAL_CORE_HAS_FFTW=1)
        endif()
    endif()
endif()

# Subdirectories
add_subdirectory(sim)
