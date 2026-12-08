# CMakeLists.txt for Admin Portal & Enterprise Data Architecture
project(SurgicalAdminPortal CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(APPLE AND EXISTS "/opt/homebrew/opt/openssl")
    list(PREPEND CMAKE_PREFIX_PATH "/opt/homebrew/opt/openssl")
endif()
find_package(OpenSSL REQUIRED)

add_library(surgical_admin_portal STATIC
    storage/encrypted_local_store.cpp
    storage/fda_audit_logger.cpp
    storage/dicom_spool_manager.cpp
    storage/flight_recorder.cpp
    core/enterprise_gateways.cpp
    server/admin_portal_server.cpp
)

target_include_directories(surgical_admin_portal PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/storage
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}/server
    ${CMAKE_CURRENT_SOURCE_DIR}/../cockpit/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../safety/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../hal/include
    ${SURGICAL_CORE_ROOT_DIR}/src/ai/include
    ${SURGICAL_CORE_ROOT_DIR}/src/ai/core
    ${SURGICAL_CORE_ROOT_DIR}/src/engine/oct_reconstruction/include
    ${SURGICAL_CORE_ROOT_DIR}/src/engine/oct_reconstruction/sim
)

target_link_libraries(surgical_admin_portal PUBLIC
    surgical_safety
    surgical_hal
    surgical_ai
    surgical_reconstruction
    surgical_sim_core
    OpenSSL::SSL
    OpenSSL::Crypto
)
