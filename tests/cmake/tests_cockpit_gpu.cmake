add_executable(test_cockpit_spirv_and_mtls test_cockpit_spirv_and_mtls.cpp)
target_link_libraries(test_cockpit_spirv_and_mtls PRIVATE
    surgical_appliance_daemon_lib
    surgical_cockpit
    surgical_renderer
    surgical_benchmark
    surgical_safety
    surgical_ai
    surgical_hal
)
target_compile_definitions(test_cockpit_spirv_and_mtls PRIVATE
    SURGICAL_CORE_TEST_ROOT_DIR="${SURGICAL_CORE_ROOT_DIR}"
)
add_test(NAME CockpitSpirvAndMtlsTestSuite COMMAND test_cockpit_spirv_and_mtls)
