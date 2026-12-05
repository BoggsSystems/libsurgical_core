#pragma once

#include <atomic>
#include <vector>
#include <cstddef>
#include <new>
#include <utility>
#include <stdexcept>

namespace SurgicalCore::HAL {

// High-performance cache-line aligned Single-Producer Single-Consumer (SPSC) Ring Buffer
// Designed for zero-copy DMA streaming without heap allocations in the hot path.
template <typename T, size_t Capacity = 64>
class alignas(64) LockFreeRingBuffer {
    static_assert((Capacity & (Capacity - 1)) == 0, "Capacity must be a power of two");

public:
    LockFreeRingBuffer() : buffer_(Capacity) {
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
    }

    ~LockFreeRingBuffer() = default;

    // Non-copyable, non-movable to protect atomic state
    LockFreeRingBuffer(const LockFreeRingBuffer&) = delete;
    LockFreeRingBuffer& operator=(const LockFreeRingBuffer&) = delete;

    [[nodiscard]] size_t capacity() const noexcept { return Capacity; }

    [[nodiscard]] bool empty() const noexcept {
        return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
    }

    [[nodiscard]] size_t size() const noexcept {
        const size_t head = head_.load(std::memory_order_acquire);
        const size_t tail = tail_.load(std::memory_order_acquire);
        return (head >= tail) ? (head - tail) : (Capacity + head - tail);
    }

    // Producer API: Claim next slot for zero-copy writing
    [[nodiscard]] T* claim_write_slot() noexcept {
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t tail = tail_.load(std::memory_order_acquire);

        if ((head - tail) >= Capacity) {
            return nullptr; // Buffer full
        }
        return &buffer_[head & Mask];
    }

    void commit_write_slot() noexcept {
        const size_t current_head = head_.load(std::memory_order_relaxed);
        head_.store(current_head + 1, std::memory_order_release);
    }

    // Consumer API: Inspect next element without copying
    [[nodiscard]] const T* peek() const noexcept {
        const size_t tail = tail_.load(std::memory_order_relaxed);
        const size_t head = head_.load(std::memory_order_acquire);

        if (tail == head) {
            return nullptr; // Buffer empty
        }
        return &buffer_[tail & Mask];
    }

    // Consumer API: Advance read pointer after consuming peek() slot
    void consume() noexcept {
        const size_t current_tail = tail_.load(std::memory_order_relaxed);
        tail_.store(current_tail + 1, std::memory_order_release);
    }

    void reset() noexcept {
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
    }

private:
    static constexpr size_t Mask = Capacity - 1;

    // Separate head and tail onto independent 64-byte cache lines to eliminate false sharing
    alignas(64) std::atomic<size_t> head_{0};
    alignas(64) std::atomic<size_t> tail_{0};
    alignas(64) std::vector<T> buffer_;
};

} // namespace SurgicalCore::HAL
