#pragma once

#include "renderer_interface.hpp"

#include <atomic>
#include <mutex>
#include <condition_variable>
#include <chrono>

namespace SurgicalCore::Renderer {

// Vulkan 1.3 Timeline Semaphore Emulator
// Ensures the compute queue (AI margin detection) and graphics queue (120 Hz render loop)
// synchronize monotonically without blocking the primary rendering loop.
class AsyncTimelineSynchronizer : public IAsyncTimelineSynchronizer {
public:
    explicit AsyncTimelineSynchronizer(uint64_t initial_value = 0);
    ~AsyncTimelineSynchronizer() override = default;

    void signal(uint64_t new_value) override;
    bool wait(uint64_t wait_value, uint64_t timeout_ns) override;
    [[nodiscard]] uint64_t get_current_value() const noexcept override;

private:
    std::atomic<uint64_t> current_value_{0};
    mutable std::mutex mutex_;
    std::condition_variable cv_;
};

} // namespace SurgicalCore::Renderer
