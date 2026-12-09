# Clinical-IO Swarm Worker Tests (EtherCAT CiA 402 + 3D SDF Virtual Fixtures)
add_executable(test_ethercat_cia402_and_virtual_fixtures
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ethercat_cia402_and_virtual_fixtures.cpp
)
target_link_libraries(test_ethercat_cia402_and_virtual_fixtures PRIVATE
    surgical_robotics
    surgical_hal
    surgical_registration
)

add_test(
    NAME EtherCatCia402AndVirtualFixturesTestSuite
    COMMAND test_ethercat_cia402_and_virtual_fixtures
)
