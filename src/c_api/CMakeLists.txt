# CMakeLists.txt for SurgicalCore OS v1.0 ABI-Stable C99/C11 OEM Partner SDK
project(SurgicalCoreCApi LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(_SC_C_API_PUBLIC_INCLUDE "${SURGICAL_CORE_ROOT_DIR}/include")
set(_SC_C_API_PRIVATE_INCLUDES
    "${SURGICAL_CORE_ROOT_DIR}/src/benchmark/include"
    "${SURGICAL_CORE_ROOT_DIR}/src/hal/include"
    "${SURGICAL_CORE_ROOT_DIR}/src/hal/virtual"
    "${SURGICAL_CORE_ROOT_DIR}/src/engine/oct_reconstruction/include"
    "${SURGICAL_CORE_ROOT_DIR}/src/engine/oct_reconstruction/core"
    "${SURGICAL_CORE_ROOT_DIR}/src/engine/registration/include"
    "${SURGICAL_CORE_ROOT_DIR}/src/engine/registration/core"
    "${SURGICAL_CORE_ROOT_DIR}/src/engine/ablation/include"
    "${SURGICAL_CORE_ROOT_DIR}/src/engine/ablation/core"
    "${SURGICAL_CORE_ROOT_DIR}/src/ai/include"
    "${SURGICAL_CORE_ROOT_DIR}/src/ai/core"
    "${SURGICAL_CORE_ROOT_DIR}/src/safety/include"
)

set(_SC_C_API_CORE_DEPS
    surgical_ablation
    surgical_robotics
    surgical_registration
    surgical_ai
    surgical_safety
    surgical_reconstruction
    surgical_hal
)

# ---------------------------------------------------------------------------
# 1. Shared C ABI Library: libsurgical_core_c.{dylib,so}
#    Self-contained headless OEM runtime (exports strictly SC_C_API symbols;
#    zero Qt6 / GUI / Vulkan dependencies).
# ---------------------------------------------------------------------------
add_library(surgical_core_c_shared SHARED
    surgical_core_c.cpp
    "${SURGICAL_CORE_ROOT_DIR}/src/benchmark/core/procedure_profile_runner.cpp"
)

set_target_properties(surgical_core_c_shared PROPERTIES
    OUTPUT_NAME "surgical_core_c"
    VERSION "${PROJECT_VERSION}"
    SOVERSION 1
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON
    INSTALL_RPATH_USE_LINK_PATH TRUE
)
if(APPLE)
    set_property(TARGET surgical_core_c_shared APPEND PROPERTY INSTALL_RPATH "@loader_path")
elseif(UNIX)
    set_property(TARGET surgical_core_c_shared APPEND PROPERTY INSTALL_RPATH "$ORIGIN")
endif()

if(NOT "${PROJECT_VERSION}" MATCHES "^[0-9]")
    set_target_properties(surgical_core_c_shared PROPERTIES VERSION "1.0.0")
endif()

target_compile_definitions(surgical_core_c_shared PRIVATE
    SURGICAL_CORE_C_BUILDING_DLL=1
    SURGICAL_CORE_ROOT_DIR_STR="${SURGICAL_CORE_ROOT_DIR}"
)

target_include_directories(surgical_core_c_shared
    PUBLIC  "${_SC_C_API_PUBLIC_INCLUDE}"
    PRIVATE ${_SC_C_API_PRIVATE_INCLUDES}
)

target_link_libraries(surgical_core_c_shared PRIVATE ${_SC_C_API_CORE_DEPS})

# ---------------------------------------------------------------------------
# 2. Static C ABI Archive: libsurgical_core_c.a
#    Reuses surgical_benchmark when built inside the full tree to avoid ODR
#    object duplication, or compiles procedure_profile_runner.cpp standalone.
# ---------------------------------------------------------------------------
set(_SC_C_STATIC_SOURCES surgical_core_c.cpp)
if(NOT TARGET surgical_benchmark)
    list(APPEND _SC_C_STATIC_SOURCES
        "${SURGICAL_CORE_ROOT_DIR}/src/benchmark/core/procedure_profile_runner.cpp"
    )
endif()

add_library(surgical_core_c_static STATIC ${_SC_C_STATIC_SOURCES})

if(MSVC)
    set_target_properties(surgical_core_c_static PROPERTIES OUTPUT_NAME "surgical_core_c_static")
else()
    set_target_properties(surgical_core_c_static PROPERTIES OUTPUT_NAME "surgical_core_c")
endif()

target_compile_definitions(surgical_core_c_static PRIVATE
    SURGICAL_CORE_ROOT_DIR_STR="${SURGICAL_CORE_ROOT_DIR}"
)

target_include_directories(surgical_core_c_static
    PUBLIC  "${_SC_C_API_PUBLIC_INCLUDE}"
    PRIVATE ${_SC_C_API_PRIVATE_INCLUDES}
)

if(TARGET surgical_benchmark)
    target_link_libraries(surgical_core_c_static PUBLIC surgical_benchmark ${_SC_C_API_CORE_DEPS})
else()
    target_link_libraries(surgical_core_c_static PUBLIC ${_SC_C_API_CORE_DEPS})
endif()
