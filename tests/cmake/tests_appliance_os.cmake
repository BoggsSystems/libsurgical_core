# Appliance OS, Stage-8A FAT-27, PKCS#11 SoftHSM2, Stage-8B Provisioning & TensorRT Zero-Copy Test Suites

add_executable(test_pkcs11_softhsm2_keystore
    "${SURGICAL_CORE_ROOT_DIR}/tests/test_pkcs11_softhsm2_keystore.cpp"
)
target_link_libraries(test_pkcs11_softhsm2_keystore PRIVATE
    surgical_security_pkcs11
    surgical_safety
    surgical_hal
)
target_compile_definitions(test_pkcs11_softhsm2_keystore PRIVATE
    SURGICAL_CORE_TEST_ROOT_DIR="${SURGICAL_CORE_ROOT_DIR}"
)
add_test(NAME Pkcs11SoftHsm2KeystoreTestSuite COMMAND test_pkcs11_softhsm2_keystore)

add_executable(test_tensorrt_backend_zerocopy
    "${SURGICAL_CORE_ROOT_DIR}/tests/test_tensorrt_backend_zerocopy.cpp"
)
target_link_libraries(test_tensorrt_backend_zerocopy PRIVATE
    surgical_ai
    surgical_reconstruction
    surgical_sim_core
)
target_compile_definitions(test_tensorrt_backend_zerocopy PRIVATE
    SURGICAL_CORE_TEST_ROOT_DIR="${SURGICAL_CORE_ROOT_DIR}"
)
add_test(NAME TensorRtBackendZerocopyTestSuite COMMAND test_tensorrt_backend_zerocopy)

find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_test(
        NAME Sc200FatRunnerTestSuite
        COMMAND "${Python3_EXECUTABLE}" "${SURGICAL_CORE_ROOT_DIR}/scripts/fat_runner/tests/test_fat_runner.py"
    )
    add_test(
        NAME Stage8BProvisionTestSuite
        COMMAND "${Python3_EXECUTABLE}" "${SURGICAL_CORE_ROOT_DIR}/scripts/stage8b_provision/tests/test_stage8b_provision.py"
    )
endif()

add_test(
    NAME OrinOsAndAarch64VerifySuite
    COMMAND /usr/bin/env bash "${SURGICAL_CORE_ROOT_DIR}/infra/orin_os_image/verify_orin_os_and_aarch64.sh"
)
