#pragma once

#include "renderer_interface.hpp"

#include <memory>

namespace SurgicalCore::Renderer {

enum class RendererBackend : uint8_t {
    VULKAN_1_3 = 0,
    CPU_REFERENCE = 1
};

class RendererFactory {
public:
    [[nodiscard]] static std::unique_ptr<IRenderer> create_renderer(
        RendererBackend backend = RendererBackend::CPU_REFERENCE);

    [[nodiscard]] static std::shared_ptr<IAsyncTimelineSynchronizer> create_synchronizer(
        uint64_t initial_value = 0);
};

} // namespace SurgicalCore::Renderer
