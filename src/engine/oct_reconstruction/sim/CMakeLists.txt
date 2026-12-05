# CMakeLists.txt for Synthetic Tissue Phantom & LC-OCT Simulator
project(SurgicalSimulator CXX)

set(SIM_SOURCES
    presets/dermatology/procedural_skin.cpp
    presets/dermatology/tumor_generator.cpp
    tissue_composer.cpp
    wave_optics.cpp
    noise_model.cpp
)

set(SIM_HEADERS
    tissue_model.hpp
    presets/dermatology/procedural_skin.hpp
    presets/dermatology/tumor_generator.hpp
    tissue_composer.hpp
    wave_optics.hpp
    noise_model.hpp
)

# Core Simulator Library
add_library(surgical_sim_core STATIC ${SIM_SOURCES} ${SIM_HEADERS})
target_include_directories(surgical_sim_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/presets/dermatology
)

if(OpenMP_CXX_FOUND)
    target_link_libraries(surgical_sim_core PUBLIC OpenMP::OpenMP_CXX)
endif()

# Standalone CLI Executable
add_executable(surgical_sim simulator_cli.cpp)
target_link_libraries(surgical_sim PRIVATE surgical_sim_core)

# Optional Python Bindings Target
option(BUILD_PYTHON_BINDINGS "Build Python/pybind11 bindings for surgical_sim" OFF)
if(BUILD_PYTHON_BINDINGS)
    find_package(pybind11 REQUIRED)
    pybind11_add_module(surgical_sim_py python_bindings.cpp)
    target_link_libraries(surgical_sim_py PRIVATE surgical_sim_core)
endif()
