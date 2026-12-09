# CMakeLists.txt for Rust Clinical Core (surgical_clinical)
project(SurgicalClinicalCore LANGUAGES CXX)

if(APPLE AND EXISTS "/opt/homebrew/opt/openssl@3")
    list(PREPEND CMAKE_PREFIX_PATH "/opt/homebrew/opt/openssl@3")
elseif(APPLE AND EXISTS "/opt/homebrew/opt/openssl")
    list(PREPEND CMAKE_PREFIX_PATH "/opt/homebrew/opt/openssl")
endif()
find_package(OpenSSL REQUIRED)

set(RUST_TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/rust_target")
set(RUST_OUTPUT_DIR "${RUST_TARGET_DIR}/release")
set(RUST_LIB_PATH "${RUST_OUTPUT_DIR}/libsurgical_clinical.a")

# Build Rust static library via Cargo (per-build target dir avoids macOS/Linux mount collisions)
add_custom_command(
    OUTPUT ${RUST_LIB_PATH}
    COMMAND ${CMAKE_COMMAND} -E env
        CARGO_TARGET_DIR=${RUST_TARGET_DIR}
        OPENSSL_INCLUDE_DIR=${OPENSSL_INCLUDE_DIR}
        cargo build --release
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    DEPENDS
        ${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml
        ${CMAKE_CURRENT_SOURCE_DIR}/build.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/tls13_shim.c
        ${CMAKE_CURRENT_SOURCE_DIR}/src/lib.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/ffi.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/tls13.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/http.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/repository.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/circuit_breaker.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/audit/mod.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/audit/atna_syslog.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/dicom/mod.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/dicom/dicomweb.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/dicom/volumetric.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/dicom/worklist.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/fhir/mod.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/fhir/models.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/fhir/dispatcher.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/spooler/mod.rs
        ${CMAKE_CURRENT_SOURCE_DIR}/src/spooler/outbox.rs
    COMMENT "Compiling surgical_clinical Rust static library via Cargo"
    VERBATIM
)

add_custom_target(build_surgical_clinical_rust DEPENDS ${RUST_LIB_PATH})

add_library(surgical_clinical STATIC IMPORTED GLOBAL)
add_dependencies(surgical_clinical build_surgical_clinical_rust)
set_target_properties(surgical_clinical PROPERTIES
    IMPORTED_LOCATION ${RUST_LIB_PATH}
    INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Link OpenSSL 3 and platform system libraries required by Rust std & tls13_shim
if(APPLE)
    target_link_libraries(surgical_clinical INTERFACE
        OpenSSL::SSL
        OpenSSL::Crypto
        "-framework CoreFoundation"
        "-framework Security"
        "-lpthread"
        "-ldl"
        "-lm"
    )
else()
    target_link_libraries(surgical_clinical INTERFACE
        OpenSSL::SSL
        OpenSSL::Crypto
        pthread
        dl
        m
    )
endif()
