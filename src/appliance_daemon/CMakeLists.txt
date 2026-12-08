# CMakeLists.txt for Standalone OpenSSL TLS 1.3 Mutual-TLS (:8443) Appliance Daemon
project(SurgicalApplianceDaemon LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(APPLE AND EXISTS "/opt/homebrew/opt/openssl")
    list(PREPEND CMAKE_PREFIX_PATH "/opt/homebrew/opt/openssl")
endif()
find_package(OpenSSL REQUIRED)

add_library(surgical_appliance_daemon_lib STATIC
    core/appliance_mtls_daemon.cpp
    include/appliance_mtls_daemon.hpp
)

target_compile_definitions(surgical_appliance_daemon_lib PRIVATE
    SURGICAL_CORE_ROOT_DIR_STR="${SURGICAL_CORE_ROOT_DIR}"
)

target_include_directories(surgical_appliance_daemon_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../benchmark/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../safety/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../ai/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../hal/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../hal/virtual
)

target_link_libraries(surgical_appliance_daemon_lib PUBLIC
    surgical_benchmark
    surgical_safety
    surgical_ai
    surgical_hal
    OpenSSL::SSL
    OpenSSL::Crypto
)

add_executable(surgical_appliance_daemon
    daemon_main.cpp
)

target_link_libraries(surgical_appliance_daemon PRIVATE
    surgical_appliance_daemon_lib
)
