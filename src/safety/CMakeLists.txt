# CMakeLists.txt for Safety Module (IEC 62304 Class C)
project(SurgicalSafety CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(APPLE AND EXISTS "/opt/homebrew/opt/openssl")
    list(PREPEND CMAKE_PREFIX_PATH "/opt/homebrew/opt/openssl")
endif()
find_package(OpenSSL REQUIRED)

add_library(surgical_safety STATIC
    core/motion_watchdog.cpp
    core/iec62304_state_machine.cpp
    core/fault_injection_harness.cpp
    core/blackbox_524b_recorder.cpp
    core/realtime_thread_guard.cpp
)

target_include_directories(surgical_safety PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}/../hal/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../hal/virtual
)

target_link_libraries(surgical_safety PUBLIC
    surgical_hal
    OpenSSL::Crypto
)
