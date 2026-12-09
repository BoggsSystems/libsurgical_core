project(SurgicalSecurityPkcs11 CXX)

if(APPLE AND EXISTS "/opt/homebrew/opt/openssl")
    list(PREPEND CMAKE_PREFIX_PATH "/opt/homebrew/opt/openssl")
endif()
find_package(OpenSSL REQUIRED)

add_library(surgical_security_pkcs11 STATIC
    include/pkcs11_min.h
    include/hardware_keystore_interface.hpp
    include/pkcs11_hardware_keystore.hpp
    core/pkcs11_hardware_keystore.cpp
)

target_include_directories(surgical_security_pkcs11 PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${SURGICAL_CORE_ROOT_DIR}/include
)

target_link_libraries(surgical_security_pkcs11 PUBLIC
    OpenSSL::Crypto
    ${CMAKE_DL_LIBS}
)
