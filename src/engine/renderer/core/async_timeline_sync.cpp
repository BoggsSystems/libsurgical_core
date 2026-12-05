#include "async_timeline_sync.hpp"

#include <algorithm>

namespace SurgicalCore::Renderer {

AsyncTimelineSynchronizer::AsyncTimelineSynchronizer(uint64_t initial_value)
    : current_value_(initial_value) {}

void AsyncTimelineSynchronizer::signal(uint64_t new_value) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        uint64_t prev = current_value_.load(std::memory_order_relaxed);
        while (new_value > prev && !current_value_.compare_exchange_weak(prev, new_value, std::memory_order_release, std::memory_order_relaxed)) {
            // retry until either current_value >= new_value or CAS succeeds
        }
    }
    cv_.notify_all();
}

bool AsyncTimelineSynchronizer::wait(uint64_t wait_value, uint64_t timeout_ns) {
    if (current_value_.load(std::memory_order_acquire) >= wait_value) {
        return true;
    }

    std::unique_lock<std::mutex> lock(mutex_);
    if (timeout_ns == 0) {
        return current_value_.load(std::memory_order_acquire) >= wait_value;
    }

    auto timeout_dur = std::chrono::nanoseconds(timeout_ns);
    return cv_.wait_for(lock, timeout_dur, [this, wait_value]() {
        return current_value_.load(std::memory_order_acquire) >= wait_value;
    });
}

uint64_t AsyncTimelineSynchronizer::get_current_value() const noexcept {
    return current_value_.load(std::memory_order_acquire);
}

} // namespace SurgicalCore::Renderer
