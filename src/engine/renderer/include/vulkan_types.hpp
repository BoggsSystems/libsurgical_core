#pragma once

#include <cstdint>
#include <array>

namespace SurgicalCore::Renderer::Vulkan {

// Vulkan 1.3 Push Constant Block matching compute shader layout (std430)
struct alignas(16) PushConstantBlock {
    // Camera uniforms (64 bytes)
    float eye_pos[4];         // vec3 + 1 pad
    float camera_dir[4];      // vec3 + 1 pad
    float camera_up[4];       // vec3 + 1 pad
    float camera_right[4];    // vec3 + 1 pad

    // Slicing plane uniforms (32 bytes)
    float slice_normal[4];    // vec3 + 1 pad
    float slice_distance_um;
    uint32_t slice_enabled;
    uint32_t slice_cross_section_only;
    uint32_t color_mode;

    // Viewport dimensions & raymarcher params (32 bytes)
    uint32_t viewport_width;
    uint32_t viewport_height;
    float ray_step_size_um;
    uint32_t max_steps;
    float early_termination_alpha;
    float ai_margin_opacity;
    uint32_t enable_ai_overlay;
    uint32_t pad0;
};
static_assert(sizeof(PushConstantBlock) == 128, "PushConstantBlock must match 128 bytes limit");

// Vulkan 1.3 Timeline Semaphore Descriptor
struct TimelineSemaphoreInfo {
    uint64_t initial_value{0};
    uint64_t signal_value{0};
    uint64_t wait_value{0};
    uint32_t queue_family_graphics{0};
    uint32_t queue_family_compute{1};
};

// Queue Transfer Barrier between Compute and Graphics queues
struct QueueTransferBarrier {
    uint32_t src_queue_family;
    uint32_t dst_queue_family;
    uint64_t buffer_offset;
    uint64_t buffer_size;
    uint64_t release_semaphore_value;
    uint64_t acquire_semaphore_value;
};

// Compute Backend Mode
enum class ComputeBackendMode : uint8_t {
    NATIVE_VULKAN_1_3,
    MOLTENVK_PORTABILITY,
    APPLE_METAL_HARDWARE_GPU,
    HEADLESS_SIMD_FALLBACK
};

// Vulkan Physical & Logical Device Information
struct VulkanDeviceInfo {
    char device_name[256]{"Portable CPU-SIMD Tile Compute Fallback (No Native VkDevice Linked)"};
    uint32_t vendor_id{0x1000}; // Portable CPU-SIMD Fallback Vendor ID
    uint32_t device_id{0x0001};
    uint32_t driver_version{1};
    uint32_t api_version{0x00403000}; // Vulkan 1.3 Compute Layout Target
    ComputeBackendMode backend_mode{ComputeBackendMode::HEADLESS_SIMD_FALLBACK};
    bool is_native_vulkan_linked{false};
    bool is_hardware_gpu{false};
    bool timeline_semaphore_supported{true};
    bool push_descriptors_supported{true};
    uint32_t max_compute_workgroup_size[3]{1024, 1024, 64};
    uint32_t max_compute_workgroup_invocations{1024};
};

// Vulkan Compute Workgroup Dispatch Dimensions
struct VulkanWorkgroupDispatch {
    uint32_t group_count_x{1};
    uint32_t group_count_y{1};
    uint32_t group_count_z{1};
};

// Push constant layout for GPU Marching Cubes
struct alignas(16) MCPushConstants {
    float volume_dim_voxels[4]; // x, y, z = dim, w = iso_threshold
    float voxel_pitch_um[4];    // x, y, z = pitch_um, w = max_output_vertices
};
static_assert(sizeof(MCPushConstants) == 32, "MCPushConstants must be 32 bytes");

} // namespace SurgicalCore::Renderer::Vulkan

