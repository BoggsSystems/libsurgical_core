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






