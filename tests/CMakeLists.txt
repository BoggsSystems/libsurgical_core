# CMakeLists.txt for Test Suite
project(SurgicalCoreTests CXX)

add_executable(test_simulation test_simulation.cpp)
target_link_libraries(test_simulation PRIVATE surgical_sim_core)

add_executable(test_vhal test_vhal.cpp)
target_link_libraries(test_vhal PRIVATE surgical_hal)

add_executable(test_reconstruction test_reconstruction.cpp)
target_link_libraries(test_reconstruction PRIVATE surgical_reconstruction surgical_sim_core)

add_executable(test_ai_segmentation test_ai_segmentation.cpp)
target_link_libraries(test_ai_segmentation PRIVATE surgical_ai surgical_reconstruction surgical_sim_core)

add_executable(test_renderer test_renderer.cpp)
target_link_libraries(test_renderer PRIVATE surgical_renderer surgical_ai surgical_reconstruction surgical_sim_core)

add_executable(test_registration test_registration.cpp)
target_link_libraries(test_registration PRIVATE surgical_registration surgical_hal surgical_ai surgical_reconstruction)

add_executable(test_ablation test_ablation.cpp)
target_link_libraries(test_ablation PRIVATE surgical_ablation surgical_registration surgical_ai surgical_reconstruction surgical_sim_core surgical_hal)

add_executable(test_safety test_safety.cpp)
target_link_libraries(test_safety PRIVATE surgical_safety surgical_hal)

add_executable(test_cockpit test_cockpit.cpp)
target_link_libraries(test_cockpit PRIVATE surgical_cockpit surgical_safety surgical_renderer surgical_ai surgical_hal)

add_executable(test_admin_portal test_admin_portal.cpp)
target_link_libraries(test_admin_portal PRIVATE surgical_admin_portal surgical_safety surgical_hal)

add_executable(test_end_to_end_benchmark test_end_to_end_benchmark.cpp)
target_link_libraries(test_end_to_end_benchmark PRIVATE
    surgical_benchmark
    surgical_cockpit
    surgical_admin_portal
    surgical_safety
    surgical_renderer
    surgical_reconstruction
    surgical_hal
)

# Phase 13: Deep Learning SwinUNETR & TensorRT AI Test Suites
add_executable(test_sliding_window_blender test_sliding_window_blender.cpp)
target_link_libraries(test_sliding_window_blender PRIVATE surgical_ai surgical_reconstruction)

add_executable(test_marching_cubes test_marching_cubes.cpp)
target_link_libraries(test_marching_cubes PRIVATE surgical_ai)

add_executable(test_margin_clearance test_margin_clearance.cpp)
target_link_libraries(test_margin_clearance PRIVATE surgical_ai)

add_executable(test_tensorrt_engine test_tensorrt_engine.cpp)
target_link_libraries(test_tensorrt_engine PRIVATE surgical_ai surgical_reconstruction surgical_sim_core)

# Simulation & Training Studio REST API Test Suite
add_executable(test_simulation_studio_api test_simulation_studio_api.cpp)
target_link_libraries(test_simulation_studio_api PRIVATE surgical_admin_portal surgical_ai surgical_sim_core surgical_reconstruction surgical_safety surgical_hal)

# Phase 14: Streaming AI Pipeline Test Suite
add_executable(test_streaming_ai_pipeline test_streaming_ai_pipeline.cpp)
target_link_libraries(test_streaming_ai_pipeline PRIVATE surgical_ai surgical_reconstruction surgical_sim_core)

# Phase 15: Real Deep Learning AI Margin Inference (ONNX) Test Suite
add_executable(test_onnx_inference test_onnx_inference.cpp)
target_link_libraries(test_onnx_inference PRIVATE surgical_ai surgical_reconstruction surgical_sim_core)

# Phase 16: Laser Toolpath Planner & Galvanometer Hardware Queue Test Suite
add_executable(test_galvo_hardware_queue test_galvo_hardware_queue.cpp)
target_link_libraries(test_galvo_hardware_queue PRIVATE
    surgical_ablation
    surgical_hal
    surgical_ai
    surgical_reconstruction
    surgical_registration
    surgical_sim_core
)

# Phase 17: Stereo Camera Calibration & Hand-Eye Tracking Test Suite
add_executable(test_stereo_calibration_tracking test_stereo_calibration_tracking.cpp)
target_link_libraries(test_stereo_calibration_tracking PRIVATE
    surgical_registration
    surgical_hal
    surgical_ai
    surgical_reconstruction
)

# Phase 18: Vulkan Hardware GPU Raymarching & Surface Meshing Test Suite
add_executable(test_vulkan_rendering test_vulkan_rendering.cpp)
target_link_libraries(test_vulkan_rendering PRIVATE
    surgical_renderer
    surgical_ai
    surgical_reconstruction
    surgical_sim_core
)

# Phase 22: Rust Clinical Data Layer & Live PACS/FHIR Test Suite
add_executable(test_clinical_data_layer test_clinical_data_layer.cpp)
target_link_libraries(test_clinical_data_layer PRIVATE
    surgical_clinical
)

add_executable(test_galvo_frame_packer test_galvo_frame_packer.cpp)
target_link_libraries(test_galvo_frame_packer PRIVATE surgical_hal)

# SurgicalCore OS v1.0 Multi-Modal HAL, ONNX Bright-Line Guard & FDA 524B Black-Box Test Suite
add_executable(test_multimodal_hal_and_524b test_multimodal_hal_and_524b.cpp)
target_link_libraries(test_multimodal_hal_and_524b PRIVATE
    surgical_safety
    surgical_ai
)
target_compile_definitions(test_multimodal_hal_and_524b PRIVATE
    SURGICAL_CORE_TEST_ROOT_DIR="${SURGICAL_CORE_ROOT_DIR}"
)

# SurgicalCore OS v1.0 Cross-Repo 4-Modality x 5-Hazard (20/20) End-to-End Profile Verification Suite
add_executable(test_multimodal_e2e_profiles test_multimodal_e2e_profiles.cpp)
target_link_libraries(test_multimodal_e2e_profiles PRIVATE
    surgical_benchmark
)

add_test(NAME SimulationTestSuite COMMAND test_simulation)
add_test(NAME VHALTestSuite COMMAND test_vhal)
add_test(NAME ReconstructionTestSuite COMMAND test_reconstruction)
add_test(NAME AISegmentationTestSuite COMMAND test_ai_segmentation)
add_test(NAME SlidingWindowBlenderTestSuite COMMAND test_sliding_window_blender)
add_test(NAME MarchingCubesTestSuite COMMAND test_marching_cubes)
add_test(NAME MarginClearanceTestSuite COMMAND test_margin_clearance)
add_test(NAME TensorRTEngineTestSuite COMMAND test_tensorrt_engine)
add_test(NAME ONNXInferenceTestSuite COMMAND test_onnx_inference)
add_test(NAME GalvoHardwareQueueTestSuite COMMAND test_galvo_hardware_queue)
add_test(NAME StereoCalibrationTrackingTestSuite COMMAND test_stereo_calibration_tracking)
add_test(NAME RendererTestSuite COMMAND test_renderer)
add_test(NAME VulkanRenderingTestSuite COMMAND test_vulkan_rendering)
add_test(NAME RegistrationTestSuite COMMAND test_registration)
add_test(NAME AblationTestSuite COMMAND test_ablation)
add_test(NAME SafetyTestSuite COMMAND test_safety)
add_test(NAME CockpitTestSuite COMMAND test_cockpit)
add_test(NAME AdminPortalTestSuite COMMAND test_admin_portal)
add_test(NAME BenchmarkTestSuite COMMAND test_end_to_end_benchmark)
add_test(NAME SimulationStudioTestSuite COMMAND test_simulation_studio_api)
add_test(NAME StreamingAIPipelineTestSuite COMMAND test_streaming_ai_pipeline)
add_test(NAME ClinicalDataLayerTestSuite COMMAND test_clinical_data_layer)
add_test(NAME GalvoFramePackerTestSuite COMMAND test_galvo_frame_packer)
add_test(NAME MultimodalHalAnd524BTestSuite COMMAND test_multimodal_hal_and_524b)
add_test(NAME MultimodalE2EProfilesTestSuite COMMAND test_multimodal_e2e_profiles)

# Hardware SystemVerilog RTL Simulation Suites (Icarus Verilog -g2012 + vvp)
find_program(IVERILOG_BIN NAMES iverilog PATHS /opt/homebrew/bin /usr/local/bin /usr/bin)
find_program(VVP_BIN NAMES vvp PATHS /opt/homebrew/bin /usr/local/bin /usr/bin)

if(IVERILOG_BIN AND VVP_BIN)
    message(STATUS "Icarus Verilog found (${IVERILOG_BIN}): registering SystemVerilog RTL CTest suites.")
    set(SC_RTL_DIR "${SURGICAL_CORE_ROOT_DIR}/hardware/rtl")
    set(SC_RTL_MODULES
        "${SC_RTL_DIR}/sc_pkg.sv"
        "${SC_RTL_DIR}/sc_galvo_fifo.sv"
        "${SC_RTL_DIR}/sc_pacer_20khz.sv"
        "${SC_RTL_DIR}/sc_xy2_100_phy.sv"
        "${SC_RTL_DIR}/sc_hifu_spi_phy.sv"
        "${SC_RTL_DIR}/sc_robot_canfd_phy.sv"
        "${SC_RTL_DIR}/sc_ire_hv_phy.sv"
        "${SC_RTL_DIR}/sc_actuator_demux.sv"
        "${SC_RTL_DIR}/sc_safety_saf01.sv"
        "${SC_RTL_DIR}/sc_reg_axi_lite.sv"
        "${SC_RTL_DIR}/sc_fpga_top.sv"
    )

    add_custom_command(
        OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/tb_sc_fpga.vvp"
        COMMAND "${IVERILOG_BIN}" -g2012 -o "${CMAKE_CURRENT_BINARY_DIR}/tb_sc_fpga.vvp"
                ${SC_RTL_MODULES} "${SC_RTL_DIR}/tb_sc_fpga.sv"
        DEPENDS ${SC_RTL_MODULES} "${SC_RTL_DIR}/tb_sc_fpga.sv"
        COMMENT "Compiling legacy SystemVerilog FPGA testbench (tb_sc_fpga.sv)"
        VERBATIM
    )

    add_custom_command(
        OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/tb_sc_multimodal_fpga.vvp"
        COMMAND "${IVERILOG_BIN}" -g2012 -o "${CMAKE_CURRENT_BINARY_DIR}/tb_sc_multimodal_fpga.vvp"
                ${SC_RTL_MODULES} "${SC_RTL_DIR}/tb_sc_multimodal_fpga.sv"
        DEPENDS ${SC_RTL_MODULES} "${SC_RTL_DIR}/tb_sc_multimodal_fpga.sv"
        COMMENT "Compiling Multi-Modal v1.0 SystemVerilog FPGA testbench (tb_sc_multimodal_fpga.sv)"
        VERBATIM
    )

    add_custom_target(surgical_rtl_testbenches ALL
        DEPENDS
            "${CMAKE_CURRENT_BINARY_DIR}/tb_sc_fpga.vvp"
            "${CMAKE_CURRENT_BINARY_DIR}/tb_sc_multimodal_fpga.vvp"
    )

    set(SC_RTL_QUOTED ${SC_RTL_MODULES})
    list(TRANSFORM SC_RTL_QUOTED PREPEND "\"")
    list(TRANSFORM SC_RTL_QUOTED APPEND "\"")
    string(JOIN " " SC_RTL_JOINED ${SC_RTL_QUOTED})

    add_test(
        NAME FpgaLegacyRtlTestSuite
        COMMAND /bin/sh -c "\"${IVERILOG_BIN}\" -g2012 -o \"${CMAKE_CURRENT_BINARY_DIR}/tb_sc_fpga.vvp\" ${SC_RTL_JOINED} \"${SC_RTL_DIR}/tb_sc_fpga.sv\" && \"${VVP_BIN}\" \"${CMAKE_CURRENT_BINARY_DIR}/tb_sc_fpga.vvp\""
    )
    add_test(
        NAME FpgaMultimodalRtlTestSuite
        COMMAND /bin/sh -c "\"${IVERILOG_BIN}\" -g2012 -o \"${CMAKE_CURRENT_BINARY_DIR}/tb_sc_multimodal_fpga.vvp\" ${SC_RTL_JOINED} \"${SC_RTL_DIR}/tb_sc_multimodal_fpga.sv\" && \"${VVP_BIN}\" \"${CMAKE_CURRENT_BINARY_DIR}/tb_sc_multimodal_fpga.vvp\""
    )
endif()






