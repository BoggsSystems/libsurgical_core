#include "vulkan_renderer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <limits>
#include <mutex>

#if defined(_OPENMP)
#include <omp.h>
#endif

#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
#include <vulkan/vulkan.h>
#include "volume_raymarch_spv.hpp"
#include "marching_cubes_spv.hpp"
#endif

namespace SurgicalCore::Renderer {

namespace {

#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)

constexpr uint32_t kMaxMcOutputVertices = 250000U;

struct alignas(16) VolumeAndShellInfoUBO {
    float    volume_dim_um[4];     // xyz = size_um, w = min_pitch_um
    float    voxel_pitch_um[4];    // xyz = pitch_um, w = grad_eps_um
    float    bg_rgba[4];           // rgb = background [0..1], a = 1.0
    float    camera_fov_params[4]; // x = half_w, y = half_h, z = time_phase, w = 0
    uint32_t palette_and_flags[4]; // x = modality_palette, y = use_modality_palette, z = enable_sdf_shells, w = has_sdf_volume
    float    sdf_shell_params[4];  // x = safety_floor_um, y = min_sdf_um, z = armed_state, w = warn_band_um
};
static_assert(sizeof(VolumeAndShellInfoUBO) == 96, "VolumeAndShellInfoUBO must be 96 bytes");

struct McSsboHeader {
    uint32_t vertex_counter;
    uint32_t tumor_threshold_bits;
    uint32_t pad1;
    uint32_t pad2;
};
static_assert(sizeof(McSsboHeader) == 16, "McSsboHeader must be 16 bytes");

struct McOutputVertexGpu {
    float pos[4];    // xyz = pos_um, w = normal.x
    float normal[4]; // x = normal.y, y = normal.z, z = reserved, w = tumor_prob
};
static_assert(sizeof(McOutputVertexGpu) == 32, "McOutputVertexGpu must be 32 bytes");

struct VulkanBufferAlloc {
    VkBuffer       buffer{VK_NULL_HANDLE};
    VkDeviceMemory memory{VK_NULL_HANDLE};
    VkDeviceSize   size{0};
    void*          mapped{nullptr};
};

struct VulkanImage3DAlloc {
    VkImage        image{VK_NULL_HANDLE};
    VkDeviceMemory memory{VK_NULL_HANDLE};
    VkImageView    view{VK_NULL_HANDLE};
    uint32_t       width{0};
    uint32_t       height{0};
    uint32_t       depth{0};
};

#endif // SURGICAL_CORE_NATIVE_VULKAN_LINKED

} // namespace

struct VulkanRenderer::VulkanContext {
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    std::mutex mutex;
    bool       ready{false};
    bool       portability_subset_enabled{false};

    VkInstance               instance{VK_NULL_HANDLE};
    VkPhysicalDevice         physical_device{VK_NULL_HANDLE};
    VkDevice                 device{VK_NULL_HANDLE};
    uint32_t                 compute_queue_family{0};
    VkQueue                  compute_queue{VK_NULL_HANDLE};
    VkCommandPool            command_pool{VK_NULL_HANDLE};
    VkCommandBuffer          command_buffer{VK_NULL_HANDLE};
    VkFence                  fence{VK_NULL_HANDLE};
    VkSampler                sampler_3d{VK_NULL_HANDLE};

    VkShaderModule           raymarch_shader{VK_NULL_HANDLE};
    VkShaderModule           mc_shader{VK_NULL_HANDLE};

    VkDescriptorSetLayout    raymarch_desc_layout{VK_NULL_HANDLE};
    VkPipelineLayout         raymarch_pipeline_layout{VK_NULL_HANDLE};
    VkPipeline               raymarch_pipeline{VK_NULL_HANDLE};

    VkDescriptorSetLayout    mc_desc_layout{VK_NULL_HANDLE};
    VkPipelineLayout         mc_pipeline_layout{VK_NULL_HANDLE};
    VkPipeline               mc_pipeline{VK_NULL_HANDLE};

    VkDescriptorPool         desc_pool{VK_NULL_HANDLE};
    VkDescriptorSet          raymarch_desc_set{VK_NULL_HANDLE};
    VkDescriptorSet          mc_desc_set{VK_NULL_HANDLE};

    VulkanBufferAlloc        ubo_buffer{};
    VulkanBufferAlloc        staging_buffer{};
    VulkanBufferAlloc        out_rgba_buffer{};
    VulkanBufferAlloc        out_depth_buffer{};
    VulkanBufferAlloc        mc_ssbo_buffer{};
    size_t                   out_pixel_capacity{0};

    VulkanImage3DAlloc       dummy_vol_image{};
    VulkanImage3DAlloc       dummy_sdf_image{};
    VulkanImage3DAlloc       svo_image{};
    VulkanImage3DAlloc       sdf_image{};

    const void*              cached_svo_ptr{nullptr};
    uint64_t                 cached_svo_gen{std::numeric_limits<uint64_t>::max()};
    uint32_t                 cached_svo_w{0};
    uint32_t                 cached_svo_h{0};
    uint32_t                 cached_svo_d{0};

    const void*              cached_sdf_ptr{nullptr};
    uint64_t                 cached_sdf_gen{std::numeric_limits<uint64_t>::max()};
    uint32_t                 cached_sdf_w{0};
    uint32_t                 cached_sdf_h{0};
    uint32_t                 cached_sdf_d{0};

    uint64_t                 raymarch_dispatch_count{0};
    uint64_t                 mc_dispatch_count{0};

    uint32_t find_memory_type(uint32_t type_filter, VkMemoryPropertyFlags props) const noexcept {
        VkPhysicalDeviceMemoryProperties mem_props{};
        vkGetPhysicalDeviceMemoryProperties(physical_device, &mem_props);
        for (uint32_t i = 0; i < mem_props.memoryTypeCount; ++i) {
            if ((type_filter & (1U << i)) != 0U &&
                (mem_props.memoryTypes[i].propertyFlags & props) == props) {
                return i;
            }
        }
        return std::numeric_limits<uint32_t>::max();
    }

    void destroy_buffer(VulkanBufferAlloc& buf) noexcept {
        if (device == VK_NULL_HANDLE) return;
        if (buf.mapped != nullptr && buf.memory != VK_NULL_HANDLE) {
            vkUnmapMemory(device, buf.memory);
        }
        if (buf.buffer != VK_NULL_HANDLE) {
            vkDestroyBuffer(device, buf.buffer, nullptr);
        }
        if (buf.memory != VK_NULL_HANDLE) {
            vkFreeMemory(device, buf.memory, nullptr);
        }
        buf = VulkanBufferAlloc{};
    }

    bool create_buffer(
        VkDeviceSize size,
        VkBufferUsageFlags usage,
        VkMemoryPropertyFlags mem_props,
        bool map_persistent,
        VulkanBufferAlloc& out) noexcept {
        destroy_buffer(out);
        if (size == 0) return false;

        VkBufferCreateInfo bci{};
        bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bci.size = size;
        bci.usage = usage;
        bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        if (vkCreateBuffer(device, &bci, nullptr, &out.buffer) != VK_SUCCESS) {
            return false;
        }

        VkMemoryRequirements req{};
        vkGetBufferMemoryRequirements(device, out.buffer, &req);
        const uint32_t mem_idx = find_memory_type(req.memoryTypeBits, mem_props);
        if (mem_idx == std::numeric_limits<uint32_t>::max()) {
            destroy_buffer(out);
            return false;
        }

        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = mem_idx;
        if (vkAllocateMemory(device, &mai, nullptr, &out.memory) != VK_SUCCESS) {
            destroy_buffer(out);
            return false;
        }

        if (vkBindBufferMemory(device, out.buffer, out.memory, 0) != VK_SUCCESS) {
            destroy_buffer(out);
            return false;
        }
        out.size = size;

        if (map_persistent) {
            if (vkMapMemory(device, out.memory, 0, size, 0, &out.mapped) != VK_SUCCESS) {
                destroy_buffer(out);
                return false;
            }
        }
        return true;
    }

    void destroy_image(VulkanImage3DAlloc& img) noexcept {
        if (device == VK_NULL_HANDLE) return;
        if (img.view != VK_NULL_HANDLE) {
            vkDestroyImageView(device, img.view, nullptr);
        }
        if (img.image != VK_NULL_HANDLE) {
            vkDestroyImage(device, img.image, nullptr);
        }
        if (img.memory != VK_NULL_HANDLE) {
            vkFreeMemory(device, img.memory, nullptr);
        }
        img = VulkanImage3DAlloc{};
    }

    bool create_3d_image(uint32_t w, uint32_t h, uint32_t d, VulkanImage3DAlloc& out) noexcept {
        destroy_image(out);
        if (w == 0 || h == 0 || d == 0) return false;

        VkImageCreateInfo ici{};
        ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        ici.imageType = VK_IMAGE_TYPE_3D;
        ici.format = VK_FORMAT_R32_SFLOAT;
        ici.extent = VkExtent3D{w, h, d};
        ici.mipLevels = 1;
        ici.arrayLayers = 1;
        ici.samples = VK_SAMPLE_COUNT_1_BIT;
        ici.tiling = VK_IMAGE_TILING_OPTIMAL;
        ici.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

        if (vkCreateImage(device, &ici, nullptr, &out.image) != VK_SUCCESS) {
            return false;
        }

        VkMemoryRequirements req{};
        vkGetImageMemoryRequirements(device, out.image, &req);
        const uint32_t mem_idx = find_memory_type(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (mem_idx == std::numeric_limits<uint32_t>::max()) {
            destroy_image(out);
            return false;
        }

        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = mem_idx;
        if (vkAllocateMemory(device, &mai, nullptr, &out.memory) != VK_SUCCESS) {
            destroy_image(out);
            return false;
        }

        if (vkBindImageMemory(device, out.image, out.memory, 0) != VK_SUCCESS) {
            destroy_image(out);
            return false;
        }

        VkImageViewCreateInfo vci{};
        vci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vci.image = out.image;
        vci.viewType = VK_IMAGE_VIEW_TYPE_3D;
        vci.format = VK_FORMAT_R32_SFLOAT;
        vci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        vci.subresourceRange.baseMipLevel = 0;
        vci.subresourceRange.levelCount = 1;
        vci.subresourceRange.baseArrayLayer = 0;
        vci.subresourceRange.layerCount = 1;
        if (vkCreateImageView(device, &vci, nullptr, &out.view) != VK_SUCCESS) {
            destroy_image(out);
            return false;
        }

        out.width = w;
        out.height = h;
        out.depth = d;
        return true;
    }

    bool ensure_staging_capacity(VkDeviceSize needed_bytes) noexcept {
        if (staging_buffer.buffer != VK_NULL_HANDLE && staging_buffer.size >= needed_bytes) {
            return true;
        }
        return create_buffer(
            needed_bytes,
            VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            true,
            staging_buffer);
    }

    bool upload_staging_to_3d_image(VulkanImage3DAlloc& img, uint32_t w, uint32_t h, uint32_t d) noexcept {
        if (img.image == VK_NULL_HANDLE || staging_buffer.buffer == VK_NULL_HANDLE) {
            return false;
        }
        if (vkResetFences(device, 1, &fence) != VK_SUCCESS) return false;
        if (vkResetCommandBuffer(command_buffer, 0) != VK_SUCCESS) return false;

        VkCommandBufferBeginInfo cbi{};
        cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        cbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        if (vkBeginCommandBuffer(command_buffer, &cbi) != VK_SUCCESS) return false;

        VkImageMemoryBarrier to_dst{};
        to_dst.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        to_dst.srcAccessMask = 0;
        to_dst.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        to_dst.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        to_dst.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        to_dst.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        to_dst.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        to_dst.image = img.image;
        to_dst.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

        vkCmdPipelineBarrier(
            command_buffer,
            VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
            VK_PIPELINE_STAGE_TRANSFER_BIT,
            0, 0, nullptr, 0, nullptr, 1, &to_dst);

        VkBufferImageCopy region{};
        region.bufferOffset = 0;
        region.bufferRowLength = 0;
        region.bufferImageHeight = 0;
        region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.imageOffset = {0, 0, 0};
        region.imageExtent = {w, h, d};

        vkCmdCopyBufferToImage(
            command_buffer,
            staging_buffer.buffer,
            img.image,
            VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
            1,
            &region);

        VkImageMemoryBarrier to_read{};
        to_read.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        to_read.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        to_read.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        to_read.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        to_read.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        to_read.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        to_read.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        to_read.image = img.image;
        to_read.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

        vkCmdPipelineBarrier(
            command_buffer,
            VK_PIPELINE_STAGE_TRANSFER_BIT,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            0, 0, nullptr, 0, nullptr, 1, &to_read);

        if (vkEndCommandBuffer(command_buffer) != VK_SUCCESS) return false;

        VkSubmitInfo si{};
        si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
        si.commandBufferCount = 1;
        si.pCommandBuffers = &command_buffer;
        if (vkQueueSubmit(compute_queue, 1, &si, fence) != VK_SUCCESS) return false;
        return vkWaitForFences(device, 1, &fence, VK_TRUE, UINT64_MAX) == VK_SUCCESS;
    }

    bool upload_svo(const SurgicalCore::Reconstruction::SVOVolume& vol) noexcept {
        const uint32_t w = vol.width();
        const uint32_t h = vol.height();
        const uint32_t d = vol.depth();
        if (w == 0 || h == 0 || d == 0) return false;

        if (svo_image.image != VK_NULL_HANDLE &&
            cached_svo_ptr == &vol &&
            cached_svo_gen == vol.generation() &&
            cached_svo_w == w && cached_svo_h == h && cached_svo_d == d) {
            return true;
        }

        if (svo_image.image == VK_NULL_HANDLE ||
            svo_image.width != w || svo_image.height != h || svo_image.depth != d) {
            if (!create_3d_image(w, h, d, svo_image)) {
                return false;
            }
        }

        const size_t total_voxels = static_cast<size_t>(w) * h * d;
        const VkDeviceSize bytes = static_cast<VkDeviceSize>(total_voxels) * sizeof(float);
        if (!ensure_staging_capacity(bytes)) {
            return false;
        }

        // SVOVolume stores (y * depth + z) * width + x; Vulkan 3D VkImage expects (z * height + y) * width + x.
        auto* dst = static_cast<float*>(staging_buffer.mapped);
        const float* src = vol.data();
        for (uint32_t z = 0; z < d; ++z) {
            for (uint32_t y = 0; y < h; ++y) {
                const size_t src_off = (static_cast<size_t>(y) * d + z) * w;
                const size_t dst_off = (static_cast<size_t>(z) * h + y) * w;
                std::memcpy(dst + dst_off, src + src_off, static_cast<size_t>(w) * sizeof(float));
            }
        }

        if (!upload_staging_to_3d_image(svo_image, w, h, d)) {
            return false;
        }

        cached_svo_ptr = &vol;
        cached_svo_gen = vol.generation();
        cached_svo_w = w;
        cached_svo_h = h;
        cached_svo_d = d;
        return true;
    }

    bool upload_sdf(const float* sdf_um_xyz, uint32_t w, uint32_t h, uint32_t d, uint64_t gen_id) noexcept {
        if (!sdf_um_xyz || w == 0 || h == 0 || d == 0) return false;

        if (sdf_image.image != VK_NULL_HANDLE &&
            cached_sdf_ptr == sdf_um_xyz &&
            cached_sdf_gen == gen_id &&
            cached_sdf_w == w && cached_sdf_h == h && cached_sdf_d == d) {
            return true;
        }

        if (sdf_image.image == VK_NULL_HANDLE ||
            sdf_image.width != w || sdf_image.height != h || sdf_image.depth != d) {
            if (!create_3d_image(w, h, d, sdf_image)) {
                return false;
            }
        }

        const VkDeviceSize bytes = static_cast<VkDeviceSize>(w) * h * d * sizeof(float);
        if (!ensure_staging_capacity(bytes)) {
            return false;
        }
        std::memcpy(staging_buffer.mapped, sdf_um_xyz, static_cast<size_t>(bytes));

        if (!upload_staging_to_3d_image(sdf_image, w, h, d)) {
            return false;
        }

        cached_sdf_ptr = sdf_um_xyz;
        cached_sdf_gen = gen_id;
        cached_sdf_w = w;
        cached_sdf_h = h;
        cached_sdf_d = d;
        return true;
    }

    bool ensure_output_buffers(size_t pixel_count) noexcept {
        if (pixel_count == 0) return false;
        if (out_rgba_buffer.buffer != VK_NULL_HANDLE &&
            out_depth_buffer.buffer != VK_NULL_HANDLE &&
            out_pixel_capacity >= pixel_count) {
            return true;
        }

        const VkDeviceSize rgba_bytes = static_cast<VkDeviceSize>(pixel_count) * sizeof(ColorRGBA8);
        const VkDeviceSize depth_bytes = static_cast<VkDeviceSize>(pixel_count) * sizeof(float);

        if (!create_buffer(
                rgba_bytes,
                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                true,
                out_rgba_buffer)) {
            return false;
        }
        if (!create_buffer(
                depth_bytes,
                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                true,
                out_depth_buffer)) {
            return false;
        }
        out_pixel_capacity = pixel_count;
        return true;
    }

    bool ensure_mc_ssbo() noexcept {
        if (mc_ssbo_buffer.buffer != VK_NULL_HANDLE) {
            return true;
        }
        const VkDeviceSize bytes =
            sizeof(McSsboHeader) + static_cast<VkDeviceSize>(kMaxMcOutputVertices) * sizeof(McOutputVertexGpu);
        return create_buffer(
            bytes,
            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            true,
            mc_ssbo_buffer);
    }

    void destroy_all() noexcept {
        if (device != VK_NULL_HANDLE) {
            vkDeviceWaitIdle(device);
        }
        destroy_image(svo_image);
        destroy_image(sdf_image);
        destroy_image(dummy_vol_image);
        destroy_image(dummy_sdf_image);

        destroy_buffer(ubo_buffer);
        destroy_buffer(staging_buffer);
        destroy_buffer(out_rgba_buffer);
        destroy_buffer(out_depth_buffer);
        destroy_buffer(mc_ssbo_buffer);

        if (device != VK_NULL_HANDLE) {
            if (desc_pool != VK_NULL_HANDLE) vkDestroyDescriptorPool(device, desc_pool, nullptr);
            if (raymarch_pipeline != VK_NULL_HANDLE) vkDestroyPipeline(device, raymarch_pipeline, nullptr);
            if (raymarch_pipeline_layout != VK_NULL_HANDLE) vkDestroyPipelineLayout(device, raymarch_pipeline_layout, nullptr);
            if (raymarch_desc_layout != VK_NULL_HANDLE) vkDestroyDescriptorSetLayout(device, raymarch_desc_layout, nullptr);
            if (mc_pipeline != VK_NULL_HANDLE) vkDestroyPipeline(device, mc_pipeline, nullptr);
            if (mc_pipeline_layout != VK_NULL_HANDLE) vkDestroyPipelineLayout(device, mc_pipeline_layout, nullptr);
            if (mc_desc_layout != VK_NULL_HANDLE) vkDestroyDescriptorSetLayout(device, mc_desc_layout, nullptr);
            if (raymarch_shader != VK_NULL_HANDLE) vkDestroyShaderModule(device, raymarch_shader, nullptr);
            if (mc_shader != VK_NULL_HANDLE) vkDestroyShaderModule(device, mc_shader, nullptr);
            if (sampler_3d != VK_NULL_HANDLE) vkDestroySampler(device, sampler_3d, nullptr);
            if (fence != VK_NULL_HANDLE) vkDestroyFence(device, fence, nullptr);
            if (command_pool != VK_NULL_HANDLE) vkDestroyCommandPool(device, command_pool, nullptr);
            vkDestroyDevice(device, nullptr);
        }
        if (instance != VK_NULL_HANDLE) {
            vkDestroyInstance(instance, nullptr);
        }
        ready = false;
        device = VK_NULL_HANDLE;
        instance = VK_NULL_HANDLE;
    }
#endif // SURGICAL_CORE_NATIVE_VULKAN_LINKED
};

VulkanRenderer::VulkanRenderer()
    : VulkanRenderer(std::make_shared<AsyncTimelineSynchronizer>(0)) {}

VulkanRenderer::VulkanRenderer(std::shared_ptr<IAsyncTimelineSynchronizer> synchronizer)
    : synchronizer_(synchronizer ? synchronizer : std::make_shared<AsyncTimelineSynchronizer>(0)),
      marching_cubes_extractor_(std::make_unique<SurgicalCore::AI::MarchingCubesExtractor>(0.50f)),
      last_frame_time_(std::chrono::high_resolution_clock::now()) {
    initialize_device();
    raymarcher_.set_step_size(config_.ray_step_size_um);
    raymarcher_.set_color_mode(config_.color_mode);
    raymarcher_.set_early_termination_alpha(config_.early_termination_alpha);
}

VulkanRenderer::~VulkanRenderer() {
    shutdown_vulkan_backend();
}

void VulkanRenderer::shutdown_vulkan_backend() noexcept {
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    if (vk_) {
        vk_->destroy_all();
        vk_.reset();
    }
#endif
}

bool VulkanRenderer::initialize_vulkan_backend() {
#if !defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    return false;
#else
#if defined(__APPLE__)
    const char* cur_icd = std::getenv("VK_ICD_FILENAMES");
    if (cur_icd == nullptr || cur_icd[0] == '\0') {
        const char* homebrew_icd = "/opt/homebrew/etc/vulkan/icd.d/MoltenVK_icd.json";
        const char* usr_local_icd = "/usr/local/etc/vulkan/icd.d/MoltenVK_icd.json";
        std::error_code ec;
        if (std::filesystem::exists(homebrew_icd, ec)) {
            setenv("VK_ICD_FILENAMES", homebrew_icd, 0);
        } else if (std::filesystem::exists(usr_local_icd, ec)) {
            setenv("VK_ICD_FILENAMES", usr_local_icd, 0);
        }
    }
#endif

    auto ctx = std::make_unique<VulkanContext>();

#if defined(__APPLE__) && defined(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME)
    uint32_t inst_ext_count = 0;
    vkEnumerateInstanceExtensionProperties(nullptr, &inst_ext_count, nullptr);
    std::vector<VkExtensionProperties> inst_exts(inst_ext_count);
    if (inst_ext_count > 0) {
        vkEnumerateInstanceExtensionProperties(nullptr, &inst_ext_count, inst_exts.data());
    }

    bool has_portability_enum = false;
    for (const auto& ext : inst_exts) {
        if (std::strcmp(ext.extensionName, VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME) == 0) {
            has_portability_enum = true;
            break;
        }
    }
#endif

    VkApplicationInfo app_info{};
    app_info.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    app_info.pApplicationName = "SurgicalCore";
    app_info.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
    app_info.pEngineName = "SurgicalRenderer";
    app_info.engineVersion = VK_MAKE_VERSION(1, 3, 0);
    app_info.apiVersion = VK_API_VERSION_1_3;

    std::vector<const char*> enabled_inst_exts;
    VkInstanceCreateInfo ici{};
    ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    ici.pApplicationInfo = &app_info;
#if defined(__APPLE__) && defined(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME)
    if (has_portability_enum) {
        enabled_inst_exts.push_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);
        ici.flags |= VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;
    }
#endif
    ici.enabledExtensionCount = static_cast<uint32_t>(enabled_inst_exts.size());
    ici.ppEnabledExtensionNames = enabled_inst_exts.empty() ? nullptr : enabled_inst_exts.data();

    if (vkCreateInstance(&ici, nullptr, &ctx->instance) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    uint32_t pd_count = 0;
    vkEnumeratePhysicalDevices(ctx->instance, &pd_count, nullptr);
    if (pd_count == 0) {
        ctx->destroy_all();
        return false;
    }
    std::vector<VkPhysicalDevice> pds(pd_count);
    vkEnumeratePhysicalDevices(ctx->instance, &pd_count, pds.data());

    int best_score = -1;
    VkPhysicalDeviceProperties best_props{};
    uint32_t best_queue_family = 0;
    bool best_has_portability_subset = false;

    for (VkPhysicalDevice pd : pds) {
        VkPhysicalDeviceProperties props{};
        vkGetPhysicalDeviceProperties(pd, &props);

        uint32_t qf_count = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(pd, &qf_count, nullptr);
        std::vector<VkQueueFamilyProperties> qfs(qf_count);
        vkGetPhysicalDeviceQueueFamilyProperties(pd, &qf_count, qfs.data());

        uint32_t found_qf = std::numeric_limits<uint32_t>::max();
        for (uint32_t i = 0; i < qf_count; ++i) {
            if ((qfs[i].queueFlags & VK_QUEUE_COMPUTE_BIT) != 0U) {
                found_qf = i;
                break;
            }
        }
        if (found_qf == std::numeric_limits<uint32_t>::max()) {
            continue;
        }

        uint32_t dev_ext_count = 0;
        vkEnumerateDeviceExtensionProperties(pd, nullptr, &dev_ext_count, nullptr);
        std::vector<VkExtensionProperties> dev_exts(dev_ext_count);
        if (dev_ext_count > 0) {
            vkEnumerateDeviceExtensionProperties(pd, nullptr, &dev_ext_count, dev_exts.data());
        }
        bool has_port_subset = false;
        for (const auto& ext : dev_exts) {
            if (std::strcmp(ext.extensionName, "VK_KHR_portability_subset") == 0) {
                has_port_subset = true;
                break;
            }
        }

        int score = 10;
        if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) score = 1000;
        else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) score = 500;
        else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU) score = 100;
        else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU) score = 10;

        if (score > best_score) {
            best_score = score;
            ctx->physical_device = pd;
            best_props = props;
            best_queue_family = found_qf;
            best_has_portability_subset = has_port_subset;
        }
    }

    if (ctx->physical_device == VK_NULL_HANDLE) {
        ctx->destroy_all();
        return false;
    }

    ctx->compute_queue_family = best_queue_family;
    ctx->portability_subset_enabled = best_has_portability_subset;

    const float queue_prio = 1.0f;
    VkDeviceQueueCreateInfo dqci{};
    dqci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    dqci.queueFamilyIndex = best_queue_family;
    dqci.queueCount = 1;
    dqci.pQueuePriorities = &queue_prio;

    std::vector<const char*> dev_exts;
    if (best_has_portability_subset) {
        dev_exts.push_back("VK_KHR_portability_subset");
    }

    VkDeviceCreateInfo dci{};
    dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    dci.queueCreateInfoCount = 1;
    dci.pQueueCreateInfos = &dqci;
    dci.enabledExtensionCount = static_cast<uint32_t>(dev_exts.size());
    dci.ppEnabledExtensionNames = dev_exts.empty() ? nullptr : dev_exts.data();

    if (vkCreateDevice(ctx->physical_device, &dci, nullptr, &ctx->device) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    vkGetDeviceQueue(ctx->device, best_queue_family, 0, &ctx->compute_queue);

    VkCommandPoolCreateInfo cpci{};
    cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    cpci.queueFamilyIndex = best_queue_family;
    if (vkCreateCommandPool(ctx->device, &cpci, nullptr, &ctx->command_pool) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    VkCommandBufferAllocateInfo cbai{};
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = ctx->command_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1;
    if (vkAllocateCommandBuffers(ctx->device, &cbai, &ctx->command_buffer) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    VkFenceCreateInfo fci{};
    fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    if (vkCreateFence(ctx->device, &fci, nullptr, &ctx->fence) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    VkFormatProperties fmt_props{};
    vkGetPhysicalDeviceFormatProperties(ctx->physical_device, VK_FORMAT_R32_SFLOAT, &fmt_props);
    const VkFilter filter_mode =
        ((fmt_props.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT) != 0U)
            ? VK_FILTER_LINEAR
            : VK_FILTER_NEAREST;

    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = filter_mode;
    sci.minFilter = filter_mode;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.maxLod = 1.0f;
    if (vkCreateSampler(ctx->device, &sci, nullptr, &ctx->sampler_3d) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    auto create_shader_mod = [&](const uint32_t* code, size_t byte_size, VkShaderModule& out_mod) -> bool {
        VkShaderModuleCreateInfo smci{};
        smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
        smci.codeSize = byte_size;
        smci.pCode = code;
        return vkCreateShaderModule(ctx->device, &smci, nullptr, &out_mod) == VK_SUCCESS;
    };

    if (!create_shader_mod(
            Shaders::kVolumeRaymarchSpv,
            Shaders::kVolumeRaymarchSpvByteSize,
            ctx->raymarch_shader) ||
        !create_shader_mod(
            Shaders::kMarchingCubesSpv,
            Shaders::kMarchingCubesSpvByteSize,
            ctx->mc_shader)) {
        ctx->destroy_all();
        return false;
    }

    // Raymarch Descriptor Set Layout (5 bindings)
    std::array<VkDescriptorSetLayoutBinding, 5> rm_bindings{};
    rm_bindings[0] = {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    rm_bindings[1] = {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    rm_bindings[2] = {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    rm_bindings[3] = {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    rm_bindings[4] = {4, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};

    VkDescriptorSetLayoutCreateInfo rm_dsl{};
    rm_dsl.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    rm_dsl.bindingCount = static_cast<uint32_t>(rm_bindings.size());
    rm_dsl.pBindings = rm_bindings.data();
    if (vkCreateDescriptorSetLayout(ctx->device, &rm_dsl, nullptr, &ctx->raymarch_desc_layout) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    VkPushConstantRange rm_pcr{};
    rm_pcr.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    rm_pcr.offset = 0;
    rm_pcr.size = sizeof(Vulkan::PushConstantBlock);

    VkPipelineLayoutCreateInfo rm_plci{};
    rm_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    rm_plci.setLayoutCount = 1;
    rm_plci.pSetLayouts = &ctx->raymarch_desc_layout;
    rm_plci.pushConstantRangeCount = 1;
    rm_plci.pPushConstantRanges = &rm_pcr;
    if (vkCreatePipelineLayout(ctx->device, &rm_plci, nullptr, &ctx->raymarch_pipeline_layout) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    VkComputePipelineCreateInfo rm_cpci{};
    rm_cpci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    rm_cpci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    rm_cpci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    rm_cpci.stage.module = ctx->raymarch_shader;
    rm_cpci.stage.pName = "main";
    rm_cpci.layout = ctx->raymarch_pipeline_layout;
    if (vkCreateComputePipelines(
            ctx->device, VK_NULL_HANDLE, 1, &rm_cpci, nullptr, &ctx->raymarch_pipeline) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    // Marching Cubes Descriptor Set Layout (2 bindings)
    std::array<VkDescriptorSetLayoutBinding, 2> mc_bindings{};
    mc_bindings[0] = {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    mc_bindings[1] = {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};

    VkDescriptorSetLayoutCreateInfo mc_dsl{};
    mc_dsl.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    mc_dsl.bindingCount = static_cast<uint32_t>(mc_bindings.size());
    mc_dsl.pBindings = mc_bindings.data();
    if (vkCreateDescriptorSetLayout(ctx->device, &mc_dsl, nullptr, &ctx->mc_desc_layout) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    VkPushConstantRange mc_pcr{};
    mc_pcr.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    mc_pcr.offset = 0;
    mc_pcr.size = sizeof(Vulkan::MCPushConstants);

    VkPipelineLayoutCreateInfo mc_plci{};
    mc_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    mc_plci.setLayoutCount = 1;
    mc_plci.pSetLayouts = &ctx->mc_desc_layout;
    mc_plci.pushConstantRangeCount = 1;
    mc_plci.pPushConstantRanges = &mc_pcr;
    if (vkCreatePipelineLayout(ctx->device, &mc_plci, nullptr, &ctx->mc_pipeline_layout) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    VkComputePipelineCreateInfo mc_cpci{};
    mc_cpci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    mc_cpci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    mc_cpci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    mc_cpci.stage.module = ctx->mc_shader;
    mc_cpci.stage.pName = "main";
    mc_cpci.layout = ctx->mc_pipeline_layout;
    if (vkCreateComputePipelines(
            ctx->device, VK_NULL_HANDLE, 1, &mc_cpci, nullptr, &ctx->mc_pipeline) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    // Descriptor Pool & Sets
    std::array<VkDescriptorPoolSize, 3> pool_sizes{};
    pool_sizes[0] = {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 4};
    pool_sizes[1] = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 4};
    pool_sizes[2] = {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 2};

    VkDescriptorPoolCreateInfo dpci{};
    dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpci.maxSets = 2;
    dpci.poolSizeCount = static_cast<uint32_t>(pool_sizes.size());
    dpci.pPoolSizes = pool_sizes.data();
    if (vkCreateDescriptorPool(ctx->device, &dpci, nullptr, &ctx->desc_pool) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }

    VkDescriptorSetLayout layouts[2] = {ctx->raymarch_desc_layout, ctx->mc_desc_layout};
    VkDescriptorSet sets[2] = {VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkDescriptorSetAllocateInfo dsai{};
    dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    dsai.descriptorPool = ctx->desc_pool;
    dsai.descriptorSetCount = 2;
    dsai.pSetLayouts = layouts;
    if (vkAllocateDescriptorSets(ctx->device, &dsai, sets) != VK_SUCCESS) {
        ctx->destroy_all();
        return false;
    }
    ctx->raymarch_desc_set = sets[0];
    ctx->mc_desc_set = sets[1];

    // Persistent UBO & 1x1x1 Dummy 3D Images
    if (!ctx->create_buffer(
            sizeof(VolumeAndShellInfoUBO),
            VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            true,
            ctx->ubo_buffer) ||
        !ctx->create_3d_image(1, 1, 1, ctx->dummy_vol_image) ||
        !ctx->create_3d_image(1, 1, 1, ctx->dummy_sdf_image) ||
        !ctx->ensure_staging_capacity(sizeof(float))) {
        ctx->destroy_all();
        return false;
    }

    *static_cast<float*>(ctx->staging_buffer.mapped) = 0.0f;
    if (!ctx->upload_staging_to_3d_image(ctx->dummy_vol_image, 1, 1, 1)) {
        ctx->destroy_all();
        return false;
    }
    *static_cast<float*>(ctx->staging_buffer.mapped) = 10000.0f;
    if (!ctx->upload_staging_to_3d_image(ctx->dummy_sdf_image, 1, 1, 1)) {
        ctx->destroy_all();
        return false;
    }

    ctx->ready = true;
    vk_ = std::move(ctx);

    const std::string suffix = best_has_portability_subset
        ? " (Vulkan 1.3 / MoltenVK Compute)"
        : " (Native Vulkan 1.3 Compute)";
    const std::string full_name = std::string(best_props.deviceName) + suffix;
    std::strncpy(device_info_.device_name, full_name.c_str(), sizeof(device_info_.device_name) - 1);
    device_info_.device_name[sizeof(device_info_.device_name) - 1] = '\0';

    device_info_.vendor_id = best_props.vendorID;
    device_info_.device_id = best_props.deviceID;
    device_info_.driver_version = best_props.driverVersion;
    device_info_.api_version = best_props.apiVersion;
    device_info_.backend_mode = best_has_portability_subset
        ? Vulkan::ComputeBackendMode::MOLTENVK_PORTABILITY
        : Vulkan::ComputeBackendMode::NATIVE_VULKAN_1_3;
    device_info_.is_native_vulkan_linked = true;
    device_info_.is_hardware_gpu = (best_props.deviceType != VK_PHYSICAL_DEVICE_TYPE_CPU);
    device_info_.timeline_semaphore_supported = true;
    device_info_.push_descriptors_supported = true;
    device_info_.max_compute_workgroup_size[0] = best_props.limits.maxComputeWorkGroupSize[0];
    device_info_.max_compute_workgroup_size[1] = best_props.limits.maxComputeWorkGroupSize[1];
    device_info_.max_compute_workgroup_size[2] = best_props.limits.maxComputeWorkGroupSize[2];
    device_info_.max_compute_workgroup_invocations = best_props.limits.maxComputeWorkGroupInvocations;
    return true;
#endif
}

void VulkanRenderer::initialize_device() {
    if (initialize_vulkan_backend()) {
        return;
    }

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    metal_raymarcher_ = std::make_unique<Metal::MetalGpuRaymarcher>();
    if (metal_raymarcher_ && metal_raymarcher_->is_available()) {
        const std::string label = metal_raymarcher_->formatted_backend_label();
        std::strncpy(
            device_info_.device_name,
            label.c_str(),
            sizeof(device_info_.device_name) - 1);
        device_info_.device_name[sizeof(device_info_.device_name) - 1] = '\0';
        device_info_.backend_mode = Vulkan::ComputeBackendMode::APPLE_METAL_HARDWARE_GPU;
        device_info_.is_native_vulkan_linked = false;
        device_info_.is_hardware_gpu = true;
        device_info_.vendor_id = 0x106B;
        return;
    }
#endif
    std::strncpy(
        device_info_.device_name,
        "Portable CPU-SIMD Tile Compute Fallback (is_native_vulkan_linked=false)",
        sizeof(device_info_.device_name) - 1);
    device_info_.device_name[sizeof(device_info_.device_name) - 1] = '\0';
    device_info_.backend_mode = Vulkan::ComputeBackendMode::HEADLESS_SIMD_FALLBACK;
    device_info_.is_native_vulkan_linked = false;
    device_info_.is_hardware_gpu = false;
    device_info_.vendor_id = 0x1000;
}

void VulkanRenderer::set_camera(const Camera3D& camera) {
    camera_ = camera;
}

void VulkanRenderer::set_slice_plane(const SlicePlane& plane) {
    slice_plane_ = plane;
}

void VulkanRenderer::set_config(const RenderConfig& config) {
    config_ = config;
    raymarcher_.set_step_size(config_.ray_step_size_um);
    raymarcher_.set_color_mode(config_.color_mode);
    raymarcher_.set_early_termination_alpha(config_.early_termination_alpha);
}

void VulkanRenderer::bind_volume(const SurgicalCore::Reconstruction::SVOVolume& volume) {
    volume_ = &volume;
}

void VulkanRenderer::bind_margin_mesh(const SurgicalCore::AI::MarginMesh& mesh) {
    margin_mesh_ = mesh;
}

RenderTelemetry VulkanRenderer::get_telemetry() const noexcept {
    return telemetry_;
}

std::shared_ptr<IAsyncTimelineSynchronizer> VulkanRenderer::get_synchronizer() const noexcept {
    return synchronizer_;
}

Vulkan::VulkanDeviceInfo VulkanRenderer::get_device_info() const noexcept {
    return device_info_;
}

bool VulkanRenderer::is_vulkan_compute_ready() const noexcept {
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    return vk_ && vk_->ready;
#else
    return false;
#endif
}

uint64_t VulkanRenderer::vulkan_dispatch_count() const noexcept {
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    return vk_ ? vk_->raymarch_dispatch_count : 0ULL;
#else
    return 0ULL;
#endif
}

uint64_t VulkanRenderer::vulkan_marching_cubes_dispatch_count() const noexcept {
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    return vk_ ? vk_->mc_dispatch_count : 0ULL;
#else
    return 0ULL;
#endif
}

void VulkanRenderer::set_backend_mode(Vulkan::ComputeBackendMode mode) noexcept {
    device_info_.backend_mode = mode;
}

bool VulkanRenderer::bind_sdf_volume(
    const float* sdf_um_xyz,
    uint32_t width,
    uint32_t height,
    uint32_t depth,
    uint64_t generation_id) {
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    if (vk_ && vk_->ready) {
        std::lock_guard<std::mutex> lock(vk_->mutex);
        has_sdf_volume_ = vk_->upload_sdf(sdf_um_xyz, width, height, depth, generation_id);
        return has_sdf_volume_;
    }
#endif
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    if (metal_raymarcher_ && metal_raymarcher_->is_available()) {
        has_sdf_volume_ = metal_raymarcher_->upload_sdf_um_volume(
            sdf_um_xyz, width, height, depth, generation_id);
        return has_sdf_volume_;
    }
#else
    (void)sdf_um_xyz;
    (void)width;
    (void)height;
    (void)depth;
    (void)generation_id;
#endif
    has_sdf_volume_ = false;
    return false;
}

void VulkanRenderer::clear_sdf_volume() noexcept {
    has_sdf_volume_ = false;
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    if (vk_) {
        std::lock_guard<std::mutex> lock(vk_->mutex);
        vk_->cached_sdf_ptr = nullptr;
        vk_->cached_sdf_gen = std::numeric_limits<uint64_t>::max();
    }
#endif
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    if (metal_raymarcher_) {
        metal_raymarcher_->clear_sdf_volume();
    }
#endif
}

void VulkanRenderer::set_sdf_shell_params(
    float safety_floor_um,
    float min_sdf_um,
    bool armed,
    float time_phase) noexcept {
    safety_floor_um_ = safety_floor_um;
    min_sdf_um_ = min_sdf_um;
    armed_state_ = armed;
    time_phase_ = time_phase;
}

void VulkanRenderer::set_sdf_warn_band_um(float warn_band_um) noexcept {
    warn_band_um_ = std::max(10.0f, warn_band_um);
}

void VulkanRenderer::set_modality_palette(uint32_t palette_index) noexcept {
    modality_palette_ = palette_index;
    use_modality_palette_ = true;
}

void VulkanRenderer::clear_modality_palette() noexcept {
    use_modality_palette_ = false;
}

const SurgicalCore::AI::MarginMesh& VulkanRenderer::get_extracted_surface_mesh() const noexcept {
    return extracted_surface_mesh_;
}

Vulkan::VulkanWorkgroupDispatch VulkanRenderer::calculate_dispatch_dimensions() const noexcept {
    Vulkan::VulkanWorkgroupDispatch dispatch;
    dispatch.group_count_x = (config_.width + 15) / 16;
    dispatch.group_count_y = (config_.height + 15) / 16;
    dispatch.group_count_z = 1;
    return dispatch;
}

Vulkan::PushConstantBlock VulkanRenderer::encode_push_constants() const noexcept {
    Vulkan::PushConstantBlock block{};

    block.eye_pos[0] = camera_.eye.x;
    block.eye_pos[1] = camera_.eye.y;
    block.eye_pos[2] = camera_.eye.z;
    block.eye_pos[3] = 1.0f;

    Vec3f forward = (camera_.target - camera_.eye).normalized();
    Vec3f right = forward.cross(camera_.up).normalized();
    Vec3f up = right.cross(forward).normalized();

    block.camera_dir[0] = forward.x;
    block.camera_dir[1] = forward.y;
    block.camera_dir[2] = forward.z;
    block.camera_dir[3] = 0.0f;

    block.camera_up[0] = up.x;
    block.camera_up[1] = up.y;
    block.camera_up[2] = up.z;
    block.camera_up[3] = 0.0f;

    block.camera_right[0] = right.x;
    block.camera_right[1] = right.y;
    block.camera_right[2] = right.z;
    block.camera_right[3] = 0.0f;

    block.slice_normal[0] = slice_plane_.normal.x;
    block.slice_normal[1] = slice_plane_.normal.y;
    block.slice_normal[2] = slice_plane_.normal.z;
    block.slice_normal[3] = 0.0f;
    block.slice_distance_um = slice_plane_.distance_um;
    block.slice_enabled = slice_plane_.enabled ? 1 : 0;
    block.slice_cross_section_only = slice_plane_.render_cross_section_only ? 1 : 0;
    block.color_mode = static_cast<uint32_t>(config_.color_mode);

    block.viewport_width = config_.width;
    block.viewport_height = config_.height;
    block.ray_step_size_um = config_.ray_step_size_um;
    block.max_steps = config_.max_steps_per_ray;
    block.early_termination_alpha = config_.early_termination_alpha;
    block.ai_margin_opacity = config_.ai_margin_opacity;
    block.enable_ai_overlay = config_.enable_ai_margin_overlay ? 1 : 0;
    block.pad0 = 0;

    return block;
}

Vulkan::MCPushConstants VulkanRenderer::encode_marching_cubes_push_constants(float iso_threshold) const noexcept {
    Vulkan::MCPushConstants mc_pc{};
    if (volume_) {
        mc_pc.volume_dim_voxels[0] = static_cast<float>(volume_->width());
        mc_pc.volume_dim_voxels[1] = static_cast<float>(volume_->height());
        mc_pc.volume_dim_voxels[2] = static_cast<float>(volume_->depth());
        mc_pc.volume_dim_voxels[3] = iso_threshold;

        const auto pitch = volume_->pitch_um();
        mc_pc.voxel_pitch_um[0] = pitch.x;
        mc_pc.voxel_pitch_um[1] = pitch.y;
        mc_pc.voxel_pitch_um[2] = pitch.z;
#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
        mc_pc.voxel_pitch_um[3] = static_cast<float>(kMaxMcOutputVertices);
#else
        mc_pc.voxel_pitch_um[3] = 250000.0f;
#endif
    }
    return mc_pc;
}

bool VulkanRenderer::extract_and_bind_marching_cubes_surface(float iso_threshold, float tumor_threshold) {
    if (!volume_) {
        return false;
    }

#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    if (vk_ && vk_->ready &&
        device_info_.backend_mode != Vulkan::ComputeBackendMode::HEADLESS_SIMD_FALLBACK) {
        std::lock_guard<std::mutex> lock(vk_->mutex);
        if (vk_->upload_svo(*volume_) && vk_->ensure_mc_ssbo()) {
            auto* header = static_cast<McSsboHeader*>(vk_->mc_ssbo_buffer.mapped);
            header->vertex_counter = 0;
            uint32_t thresh_bits = 0;
            std::memcpy(&thresh_bits, &tumor_threshold, sizeof(uint32_t));
            header->tumor_threshold_bits = thresh_bits;
            header->pad1 = 0;
            header->pad2 = 0;

            VkDescriptorImageInfo img_info{};
            img_info.sampler = vk_->sampler_3d;
            img_info.imageView = vk_->svo_image.view;
            img_info.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

            VkDescriptorBufferInfo buf_info{};
            buf_info.buffer = vk_->mc_ssbo_buffer.buffer;
            buf_info.offset = 0;
            buf_info.range = vk_->mc_ssbo_buffer.size;

            std::array<VkWriteDescriptorSet, 2> writes{};
            writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[0].dstSet = vk_->mc_desc_set;
            writes[0].dstBinding = 0;
            writes[0].descriptorCount = 1;
            writes[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            writes[0].pImageInfo = &img_info;

            writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[1].dstSet = vk_->mc_desc_set;
            writes[1].dstBinding = 1;
            writes[1].descriptorCount = 1;
            writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            writes[1].pBufferInfo = &buf_info;

            vkUpdateDescriptorSets(vk_->device, static_cast<uint32_t>(writes.size()), writes.data(), 0, nullptr);

            const Vulkan::MCPushConstants mc_pc = encode_marching_cubes_push_constants(iso_threshold);
            const uint32_t gx = (volume_->width() + 7U) / 8U;
            const uint32_t gy = (volume_->height() + 7U) / 8U;
            const uint32_t gz = (volume_->depth() + 7U) / 8U;

            bool dispatched = false;
            if (vkResetFences(vk_->device, 1, &vk_->fence) == VK_SUCCESS &&
                vkResetCommandBuffer(vk_->command_buffer, 0) == VK_SUCCESS) {
                VkCommandBufferBeginInfo cbi{};
                cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                cbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                if (vkBeginCommandBuffer(vk_->command_buffer, &cbi) == VK_SUCCESS) {
                    vkCmdBindPipeline(vk_->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, vk_->mc_pipeline);
                    vkCmdBindDescriptorSets(
                        vk_->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                        vk_->mc_pipeline_layout, 0, 1, &vk_->mc_desc_set, 0, nullptr);
                    vkCmdPushConstants(
                        vk_->command_buffer, vk_->mc_pipeline_layout,
                        VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(mc_pc), &mc_pc);
                    vkCmdDispatch(vk_->command_buffer, gx, gy, gz);

                    VkMemoryBarrier mb{};
                    mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
                    mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
                    mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
                    vkCmdPipelineBarrier(
                        vk_->command_buffer,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                        VK_PIPELINE_STAGE_HOST_BIT,
                        0, 1, &mb, 0, nullptr, 0, nullptr);

                    if (vkEndCommandBuffer(vk_->command_buffer) == VK_SUCCESS) {
                        VkSubmitInfo si{};
                        si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
                        si.commandBufferCount = 1;
                        si.pCommandBuffers = &vk_->command_buffer;
                        if (vkQueueSubmit(vk_->compute_queue, 1, &si, vk_->fence) == VK_SUCCESS &&
                            vkWaitForFences(vk_->device, 1, &vk_->fence, VK_TRUE, UINT64_MAX) == VK_SUCCESS) {
                            dispatched = true;
                        }
                    }
                }
            }

            if (dispatched) {
                ++vk_->mc_dispatch_count;
                const uint32_t raw_count = header->vertex_counter;
                const uint32_t v_count = std::min(raw_count, kMaxMcOutputVertices);
                const auto* gpu_verts = reinterpret_cast<const McOutputVertexGpu*>(
                    static_cast<const uint8_t*>(vk_->mc_ssbo_buffer.mapped) + sizeof(McSsboHeader));

                extracted_surface_mesh_.clear();
                const auto pitch = volume_->pitch_um();
                extracted_surface_mesh_.voxel_pitch_um = {pitch.x, pitch.y, pitch.z};
                extracted_surface_mesh_.vertices.resize(v_count);
                extracted_surface_mesh_.indices.resize(v_count);

                SurgicalCore::AI::Vec3f bmin{1e9f, 1e9f, 1e9f};
                SurgicalCore::AI::Vec3f bmax{-1e9f, -1e9f, -1e9f};
                for (uint32_t i = 0; i < v_count; ++i) {
                    const auto& gv = gpu_verts[i];
                    SurgicalCore::AI::MarginVertex mv{};
                    mv.pos = {gv.pos[0], gv.pos[1], gv.pos[2]};
                    mv.normal = {gv.pos[3], gv.normal[0], gv.normal[1]};
                    mv.tumor_probability = gv.normal[3];
                    mv.classification = (mv.tumor_probability >= 0.50f)
                        ? SurgicalCore::AI::TissueClass::TARGET_PATHOLOGY
                        : SurgicalCore::AI::TissueClass::NORMAL_TISSUE;
                    extracted_surface_mesh_.vertices[i] = mv;
                    extracted_surface_mesh_.indices[i] = i;

                    bmin.x = std::min(bmin.x, mv.pos.x);
                    bmin.y = std::min(bmin.y, mv.pos.y);
                    bmin.z = std::min(bmin.z, mv.pos.z);
                    bmax.x = std::max(bmax.x, mv.pos.x);
                    bmax.y = std::max(bmax.y, mv.pos.y);
                    bmax.z = std::max(bmax.z, mv.pos.z);
                }
                if (v_count > 0) {
                    extracted_surface_mesh_.bounds.min = bmin;
                    extracted_surface_mesh_.bounds.max = bmax;
                }
                return true;
            }
        }
    }
#endif

    // CPU-SIMD Fallback (MarchingCubesExtractor)
    const uint32_t w = volume_->width();
    const uint32_t h = volume_->height();
    const uint32_t d = volume_->depth();
    const auto pitch = volume_->pitch_um();

    SurgicalCore::AI::Vec3f ai_pitch{pitch.x, pitch.y, pitch.z};
    SurgicalCore::AI::VoxelProbabilityMap prob_map(w, h, d, ai_pitch);

    for (uint32_t z = 0; z < d; ++z) {
        for (uint32_t y = 0; y < h; ++y) {
            for (uint32_t x = 0; x < w; ++x) {
                float db = volume_->get_voxel(x, y, z);
                float norm_prob = (db >= iso_threshold)
                    ? std::clamp((db - iso_threshold) / 40.0f + 0.50f, 0.50f, 1.0f)
                    : 0.0f;
                auto cls = (db >= tumor_threshold) ? SurgicalCore::AI::TissueClass::TARGET_PATHOLOGY
                                                   : SurgicalCore::AI::TissueClass::NORMAL_TISSUE;
                prob_map.set_voxel(x, y, z, norm_prob, cls);
            }
        }
    }

    marching_cubes_extractor_->set_iso_threshold(0.50f);
    extracted_surface_mesh_.vertices.clear();
    extracted_surface_mesh_.indices.clear();

    return marching_cubes_extractor_->extract_mesh(prob_map, extracted_surface_mesh_);
}

bool VulkanRenderer::render_frame(Framebuffer& target) {
    if (!volume_) {
        return false;
    }

    auto start_time = std::chrono::high_resolution_clock::now();

    if (target.width() != config_.width || target.height() != config_.height) {
        target.resize(config_.width, config_.height);
    }

    Vec3f forward = (camera_.target - camera_.eye).normalized();
    Vec3f right = forward.cross(camera_.up).normalized();
    Vec3f up = right.cross(forward).normalized();

    const float fov_rad = camera_.fov_y_degrees * (3.141592653589793f / 180.0f);
    const float half_h = std::tan(fov_rad * 0.5f);
    const float aspect = static_cast<float>(config_.width) / static_cast<float>(config_.height);
    const float half_w = aspect * half_h;

    const uint32_t width = config_.width;
    const uint32_t height = config_.height;
    const uint64_t rays_cast_count = static_cast<uint64_t>(width) * height;
    const bool need_mesh_overlay = config_.enable_ai_margin_overlay && !margin_mesh_.vertices.empty();

#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    if (vk_ && vk_->ready &&
        device_info_.backend_mode != Vulkan::ComputeBackendMode::HEADLESS_SIMD_FALLBACK &&
        device_info_.backend_mode != Vulkan::ComputeBackendMode::APPLE_METAL_HARDWARE_GPU) {
        std::lock_guard<std::mutex> lock(vk_->mutex);
        const size_t pix_count = static_cast<size_t>(width) * static_cast<size_t>(height);

        if (vk_->upload_svo(*volume_) && vk_->ensure_output_buffers(pix_count)) {
            const auto pitch = volume_->pitch_um();
            const float min_pitch = std::max(0.1f, std::min({pitch.x, pitch.y, pitch.z}));
            const bool active_sdf = has_sdf_volume_ && (vk_->sdf_image.view != VK_NULL_HANDLE);
            const bool shells_on = active_sdf && config_.enable_ai_margin_overlay;
            const uint32_t eff_armed = (min_sdf_um_ < safety_floor_um_) ? 2U : (armed_state_ ? 1U : 0U);

            VolumeAndShellInfoUBO ubo{};
            ubo.volume_dim_um[0] = static_cast<float>(volume_->width()) * pitch.x;
            ubo.volume_dim_um[1] = static_cast<float>(volume_->height()) * pitch.y;
            ubo.volume_dim_um[2] = static_cast<float>(volume_->depth()) * pitch.z;
            ubo.volume_dim_um[3] = min_pitch;

            ubo.voxel_pitch_um[0] = pitch.x;
            ubo.voxel_pitch_um[1] = pitch.y;
            ubo.voxel_pitch_um[2] = pitch.z;
            ubo.voxel_pitch_um[3] = min_pitch * 0.9f;

            ubo.bg_rgba[0] = static_cast<float>(config_.background_color.r) / 255.0f;
            ubo.bg_rgba[1] = static_cast<float>(config_.background_color.g) / 255.0f;
            ubo.bg_rgba[2] = static_cast<float>(config_.background_color.b) / 255.0f;
            ubo.bg_rgba[3] = 1.0f;

            ubo.camera_fov_params[0] = half_w;
            ubo.camera_fov_params[1] = half_h;
            ubo.camera_fov_params[2] = time_phase_;
            ubo.camera_fov_params[3] = 0.0f;

            ubo.palette_and_flags[0] = modality_palette_;
            ubo.palette_and_flags[1] = use_modality_palette_ ? 1U : 0U;
            ubo.palette_and_flags[2] = shells_on ? 1U : 0U;
            ubo.palette_and_flags[3] = active_sdf ? 1U : 0U;

            ubo.sdf_shell_params[0] = safety_floor_um_;
            ubo.sdf_shell_params[1] = min_sdf_um_;
            ubo.sdf_shell_params[2] = static_cast<float>(eff_armed);
            ubo.sdf_shell_params[3] = warn_band_um_;

            std::memcpy(vk_->ubo_buffer.mapped, &ubo, sizeof(ubo));

            VkDescriptorBufferInfo out_rgba_info{vk_->out_rgba_buffer.buffer, 0, static_cast<VkDeviceSize>(pix_count) * sizeof(ColorRGBA8)};
            VkDescriptorBufferInfo out_depth_info{vk_->out_depth_buffer.buffer, 0, static_cast<VkDeviceSize>(pix_count) * sizeof(float)};
            VkDescriptorImageInfo vol_img_info{vk_->sampler_3d, vk_->svo_image.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            VkDescriptorImageInfo sdf_img_info{
                vk_->sampler_3d,
                active_sdf ? vk_->sdf_image.view : vk_->dummy_sdf_image.view,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            VkDescriptorBufferInfo ubo_info{vk_->ubo_buffer.buffer, 0, sizeof(VolumeAndShellInfoUBO)};

            std::array<VkWriteDescriptorSet, 5> writes{};
            writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[0].dstSet = vk_->raymarch_desc_set;
            writes[0].dstBinding = 0;
            writes[0].descriptorCount = 1;
            writes[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            writes[0].pBufferInfo = &out_rgba_info;

            writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[1].dstSet = vk_->raymarch_desc_set;
            writes[1].dstBinding = 1;
            writes[1].descriptorCount = 1;
            writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            writes[1].pBufferInfo = &out_depth_info;

            writes[2].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[2].dstSet = vk_->raymarch_desc_set;
            writes[2].dstBinding = 2;
            writes[2].descriptorCount = 1;
            writes[2].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            writes[2].pImageInfo = &vol_img_info;

            writes[3].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[3].dstSet = vk_->raymarch_desc_set;
            writes[3].dstBinding = 3;
            writes[3].descriptorCount = 1;
            writes[3].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            writes[3].pImageInfo = &sdf_img_info;

            writes[4].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[4].dstSet = vk_->raymarch_desc_set;
            writes[4].dstBinding = 4;
            writes[4].descriptorCount = 1;
            writes[4].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
            writes[4].pBufferInfo = &ubo_info;

            vkUpdateDescriptorSets(vk_->device, static_cast<uint32_t>(writes.size()), writes.data(), 0, nullptr);

            const Vulkan::PushConstantBlock pc = encode_push_constants();
            const Vulkan::VulkanWorkgroupDispatch wg = calculate_dispatch_dimensions();

            bool ok = false;
            if (vkResetFences(vk_->device, 1, &vk_->fence) == VK_SUCCESS &&
                vkResetCommandBuffer(vk_->command_buffer, 0) == VK_SUCCESS) {
                VkCommandBufferBeginInfo cbi{};
                cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                cbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                if (vkBeginCommandBuffer(vk_->command_buffer, &cbi) == VK_SUCCESS) {
                    vkCmdBindPipeline(vk_->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, vk_->raymarch_pipeline);
                    vkCmdBindDescriptorSets(
                        vk_->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                        vk_->raymarch_pipeline_layout, 0, 1, &vk_->raymarch_desc_set, 0, nullptr);
                    vkCmdPushConstants(
                        vk_->command_buffer, vk_->raymarch_pipeline_layout,
                        VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc), &pc);
                    vkCmdDispatch(vk_->command_buffer, wg.group_count_x, wg.group_count_y, wg.group_count_z);

                    VkMemoryBarrier mb{};
                    mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
                    mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
                    mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
                    vkCmdPipelineBarrier(
                        vk_->command_buffer,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                        VK_PIPELINE_STAGE_HOST_BIT,
                        0, 1, &mb, 0, nullptr, 0, nullptr);

                    if (vkEndCommandBuffer(vk_->command_buffer) == VK_SUCCESS) {
                        VkSubmitInfo si{};
                        si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
                        si.commandBufferCount = 1;
                        si.pCommandBuffers = &vk_->command_buffer;
                        if (vkQueueSubmit(vk_->compute_queue, 1, &si, vk_->fence) == VK_SUCCESS &&
                            vkWaitForFences(vk_->device, 1, &vk_->fence, VK_TRUE, UINT64_MAX) == VK_SUCCESS) {
                            ok = true;
                        }
                    }
                }
            }

            if (ok) {
                ++vk_->raymarch_dispatch_count;
                std::memcpy(target.data(), vk_->out_rgba_buffer.mapped, pix_count * sizeof(ColorRGBA8));
                std::memcpy(target.depth_data(), vk_->out_depth_buffer.mapped, pix_count * sizeof(float));

                if (need_mesh_overlay) {
                    render_margin_overlay(target, half_w, half_h, forward, right, up);
                }

                auto end_time = std::chrono::high_resolution_clock::now();
                float elapsed_ms = std::chrono::duration<float, std::milli>(end_time - start_time).count();
                telemetry_.frame_time_ms = elapsed_ms;
                telemetry_.fps = (elapsed_ms > 0.0f) ? (1000.0f / elapsed_ms) : 120.0f;
                telemetry_.rays_cast = rays_cast_count;
                telemetry_.timeline_semaphore_value = synchronizer_->get_current_value();
                return true;
            }
        }
    }
#endif

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    if (metal_raymarcher_ && metal_raymarcher_->is_available() &&
        device_info_.backend_mode == Vulkan::ComputeBackendMode::APPLE_METAL_HARDWARE_GPU) {
        if (metal_raymarcher_->upload_svo_volume(*volume_)) {
            Metal::MetalRaymarchParams mp{};
            mp.camera               = camera_;
            mp.slice_plane          = slice_plane_;
            mp.render_config        = config_;
            mp.modality_palette     = modality_palette_;
            mp.use_modality_palette = use_modality_palette_;
            mp.enable_sdf_shells    = has_sdf_volume_ && config_.enable_ai_margin_overlay;
            mp.safety_floor_um      = safety_floor_um_;
            mp.min_sdf_um           = min_sdf_um_;
            mp.armed_state          = (min_sdf_um_ < safety_floor_um_) ? 2u : (armed_state_ ? 1u : 0u);
            mp.time_phase           = time_phase_;
            mp.write_depth_buffer   = need_mesh_overlay;

            double gpu_ms = 0.0;
            if (metal_raymarcher_->dispatch_raymarch(mp, target, &gpu_ms)) {
                if (need_mesh_overlay) {
                    render_margin_overlay(target, half_w, half_h, forward, right, up);
                }
                auto end_time = std::chrono::high_resolution_clock::now();
                float elapsed_ms = std::chrono::duration<float, std::milli>(end_time - start_time).count();
                telemetry_.frame_time_ms = elapsed_ms;
                telemetry_.fps = (elapsed_ms > 0.0f) ? (1000.0f / elapsed_ms) : 120.0f;
                telemetry_.rays_cast = rays_cast_count;
                telemetry_.timeline_semaphore_value = synchronizer_->get_current_value();
                return true;
            }
        }
    }
#endif

    // CPU-SIMD Fallback Path
    target.clear(config_.background_color);

#if defined(_OPENMP)
    #pragma omp parallel for schedule(dynamic, 16)
#endif
    for (int y = 0; y < static_cast<int>(height); ++y) {
        float v = (1.0f - 2.0f * (y + 0.5f) / static_cast<float>(height)) * half_h;

        for (uint32_t x = 0; x < width; ++x) {
            float u = (2.0f * (x + 0.5f) / static_cast<float>(width) - 1.0f) * half_w;

            Vec3f ray_dir = (forward + right * u + up * v).normalized();
            float hit_depth{1e9f};

            ColorRGBA32F ray_col = raymarcher_.march_ray(camera_.eye, ray_dir, slice_plane_, *volume_, hit_depth);

            if (ray_col.a > 0.001f) {
                float bg_r = config_.background_color.r / 255.0f;
                float bg_g = config_.background_color.g / 255.0f;
                float bg_b = config_.background_color.b / 255.0f;

                float final_r = ray_col.r + bg_r * (1.0f - ray_col.a);
                float final_g = ray_col.g + bg_g * (1.0f - ray_col.a);
                float final_b = ray_col.b + bg_b * (1.0f - ray_col.a);

                auto to_u8 = [](float val) -> uint8_t {
                    return static_cast<uint8_t>(std::clamp(val * 255.0f + 0.5f, 0.0f, 255.0f));
                };

                ColorRGBA8 out_col{to_u8(final_r), to_u8(final_g), to_u8(final_b), 255};
                target.set_pixel(x, static_cast<uint32_t>(y), out_col, hit_depth);
            }
        }
    }

    if (config_.enable_ai_margin_overlay) {
        if (!margin_mesh_.vertices.empty()) {
            render_margin_overlay(target, half_w, half_h, forward, right, up);
        }
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    float elapsed_ms = std::chrono::duration<float, std::milli>(end_time - start_time).count();

    telemetry_.frame_time_ms = elapsed_ms;
    telemetry_.fps = (elapsed_ms > 0.0f) ? (1000.0f / elapsed_ms) : 120.0f;
    telemetry_.rays_cast = rays_cast_count;
    telemetry_.timeline_semaphore_value = synchronizer_->get_current_value();

    return true;
}

void VulkanRenderer::render_margin_overlay(
    Framebuffer& target, float half_w, float half_h,
    const Vec3f& forward, const Vec3f& right, const Vec3f& up) {
    const uint32_t width = target.width();
    const uint32_t height = target.height();
    const float opacity = config_.ai_margin_opacity;

    for (const auto& v : margin_mesh_.vertices) {
        Vec3f p_cam{v.pos.x - camera_.eye.x, v.pos.y - camera_.eye.y, v.pos.z - camera_.eye.z};
        float z_cam = p_cam.dot(forward);

        if (z_cam <= camera_.near_plane_um || z_cam >= camera_.far_plane_um) {
            continue;
        }

        float x_cam = p_cam.dot(right);
        float y_cam = p_cam.dot(up);

        float screen_u = (x_cam / (z_cam * half_w) + 1.0f) * 0.5f;
        float screen_v = (1.0f - (y_cam / (z_cam * half_h))) * 0.5f;

        if (screen_u < 0.0f || screen_u >= 1.0f || screen_v < 0.0f || screen_v >= 1.0f) {
            continue;
        }

        int px = static_cast<int>(screen_u * width);
        int py = static_cast<int>(screen_v * height);

        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                int sx = px + dx;
                int sy = py + dy;
                if (sx >= 0 && sx < static_cast<int>(width) && sy >= 0 && sy < static_cast<int>(height)) {
                    float cur_depth = target.get_depth(sx, sy);
                    if (z_cam <= cur_depth + 25.0f) {
                        ColorRGBA8 base = target.get_pixel(sx, sy);
                        uint8_t mr = (v.tumor_probability >= 0.50f) ? 255 : 30;
                        uint8_t mg = (v.tumor_probability >= 0.50f) ? 35 : 220;
                        uint8_t mb = 40;

                        uint8_t out_r = static_cast<uint8_t>(base.r * (1.0f - opacity) + mr * opacity);
                        uint8_t out_g = static_cast<uint8_t>(base.g * (1.0f - opacity) + mg * opacity);
                        uint8_t out_b = static_cast<uint8_t>(base.b * (1.0f - opacity) + mb * opacity);

                        target.set_pixel(sx, sy, ColorRGBA8{out_r, out_g, out_b, 255}, z_cam);
                    }
                }
            }
        }
    }
}

} // namespace SurgicalCore::Renderer
