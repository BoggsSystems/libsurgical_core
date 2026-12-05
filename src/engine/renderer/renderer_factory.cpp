#include "renderer_factory.hpp"
#include "cpu_renderer.hpp"
#include "vulkan_renderer.hpp"
#include "async_timeline_sync.hpp"

namespace SurgicalCore::Renderer {

std::unique_ptr<IRenderer> RendererFactory::create_renderer(RendererBackend backend) {
    if (backend == RendererBackend::VULKAN_1_3) {
        return std::make_unique<VulkanRenderer>();
    }
    return std::make_unique<CPURenderer>();
}

std::shared_ptr<IAsyncTimelineSynchronizer> RendererFactory::create_synchronizer(uint64_t initial_value) {
    return std::make_shared<AsyncTimelineSynchronizer>(initial_value);
}

} // namespace SurgicalCore::Renderer
