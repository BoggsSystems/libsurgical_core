#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace SurgicalCore::Safety {

struct RealtimeThreadConfig {
    uint64_t period_ns{1'000'000ULL}; // Default 1 kHz (1,000,000 ns); e.g. 50,000 ns for 20 kHz
    int      fifo_priority{80};       // POSIX SCHED_FIFO priority [1..99]
    int      pin_cpu_core{-1};        // >= 0 pins thread to specific CPU core on Linux
    bool     lock_memory_pages{true}; // Attempt mlockall(MCL_CURRENT | MCL_FUTURE)
    bool     enable_time_constraint{true};
};

struct RealtimeCapabilityStatus {
    bool mlockall_succeeded{false};
    int  mlockall_errno{0};
    bool sched_fifo_succeeded{false};
    int  sched_fifo_errno{0};
    bool cpu_affinity_succeeded{false};
    int  cpu_affinity_errno{0};
    bool qos_or_mach_realtime_succeeded{false};
};

struct RealtimeJitterStats {
    uint64_t period_ns{0};
    uint64_t cycles_executed{0};
    uint64_t deadline_overruns{0};
    uint64_t min_jitter_ns{0};
    double   mean_jitter_ns{0.0};
    uint64_t p99_jitter_ns{0};
    uint64_t max_jitter_ns{0};
};

/**
 * @brief IEC 62304 Class C Real-Time Thread Determinism Guard & Drift-Free Periodic Pacer.
 *
 * Applies:
 *  - `mlockall(MCL_CURRENT | MCL_FUTURE)` (graceful capability status report when unprivileged)
 *  - `SCHED_FIFO` real-time scheduling (`pthread_setschedparam`) + Linux `CPU_SET` affinity
 *  - macOS `QOS_CLASS_USER_INTERACTIVE` + Mach `THREAD_TIME_CONSTRAINT_POLICY`
 *  - Drift-free absolute deadline sleeper (`clock_nanosleep(TIMER_ABSTIME)` / `mach_wait_until`)
 *  - Zero-heap cycle wakeup jitter ring & percentile statistics (`min / mean / p99 / max` ns)
 */
class RealtimeThreadGuard {
public:
    static constexpr size_t kJitterWindowCapacity = 4096;
    static constexpr size_t kHistogramBuckets     = 32;

    explicit RealtimeThreadGuard(const RealtimeThreadConfig& config = {});
    ~RealtimeThreadGuard();

    RealtimeThreadGuard(const RealtimeThreadGuard&) = delete;
    RealtimeThreadGuard& operator=(const RealtimeThreadGuard&) = delete;

    /// Applies memory locking, real-time scheduler priority/QoS, and initializes the absolute deadline clock.
    RealtimeCapabilityStatus activate() noexcept;

    /// Resets the periodic timer anchor and clears accumulated jitter telemetry.
    void reset_period(uint64_t period_ns) noexcept;

    /// Sleeps deterministically until the next drift-free absolute period boundary and records wakeup jitter (ns).
    /// Zero heap allocations; returns measured absolute wakeup jitter in nanoseconds.
    uint64_t wait_next_period() noexcept;

    [[nodiscard]] const RealtimeCapabilityStatus& capability_status() const noexcept { return status_; }
    [[nodiscard]] RealtimeJitterStats get_jitter_stats() const noexcept;
    [[nodiscard]] const std::array<uint32_t, kHistogramBuckets>& jitter_histogram_us() const noexcept {
        return histogram_us_;
    }

    [[nodiscard]] static uint64_t monotonic_now_ns() noexcept;

private:
    RealtimeThreadConfig     config_{};
    RealtimeCapabilityStatus status_{};
    bool                     schedule_restored_needed_{false};
    int                      prev_sched_policy_{0};
    int                      prev_sched_priority_{0};

    bool     deadline_initialized_{false};
    uint64_t next_deadline_ns_{0};

    uint64_t cycles_executed_{0};
    uint64_t deadline_overruns_{0};
    uint64_t min_jitter_ns_{0};
    uint64_t max_jitter_ns_{0};
    uint64_t sum_jitter_ns_{0};

    std::array<uint64_t, kJitterWindowCapacity> jitter_samples_ns_{};
    std::array<uint32_t, kHistogramBuckets>     histogram_us_{};
};

} // namespace SurgicalCore::Safety
