#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "realtime_thread_guard.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <limits>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#if defined(__linux__)
#include <sys/resource.h>
#endif
#include <time.h>

#if defined(__APPLE__)
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <pthread/qos.h>
#endif

namespace SurgicalCore::Safety {

namespace {

#if defined(__APPLE__)
const mach_timebase_info_data_t& mach_tb() noexcept {
    static const mach_timebase_info_data_t info = []() {
        mach_timebase_info_data_t tb{};
        (void)mach_timebase_info(&tb);
        if (tb.numer == 0U) tb.numer = 1U;
        if (tb.denom == 0U) tb.denom = 1U;
        return tb;
    }();
    return info;
}

uint64_t ns_to_mach_abs(uint64_t ns) noexcept {
    const auto& tb = mach_tb();
    return static_cast<uint64_t>((static_cast<__uint128_t>(ns) * tb.denom) / tb.numer);
}

uint64_t mach_abs_to_ns(uint64_t ticks) noexcept {
    const auto& tb = mach_tb();
    return static_cast<uint64_t>((static_cast<__uint128_t>(ticks) * tb.numer) / tb.denom);
}
#endif

} // namespace

RealtimeThreadGuard::RealtimeThreadGuard(const RealtimeThreadConfig& config)
    : config_(config)
{
    if (config_.period_ns == 0ULL) {
        config_.period_ns = 1'000'000ULL;
    }
    reset_period(config_.period_ns);
}

RealtimeThreadGuard::~RealtimeThreadGuard() {
    if (schedule_restored_needed_) {
        sched_param sp{};
        sp.sched_priority = prev_sched_priority_;
        (void)pthread_setschedparam(pthread_self(), prev_sched_policy_, &sp);
    }
}

uint64_t RealtimeThreadGuard::monotonic_now_ns() noexcept {
#if defined(__APPLE__)
    return mach_abs_to_ns(mach_absolute_time());
#elif defined(__linux__)
    timespec ts{};
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + static_cast<uint64_t>(ts.tv_nsec);
#else
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
#endif
}

RealtimeCapabilityStatus RealtimeThreadGuard::activate() noexcept {
    status_ = RealtimeCapabilityStatus{};

    // 1. Lock process virtual address space pages in RAM to prevent major/minor page faults on hot path
    if (config_.lock_memory_pages) {
        errno = 0;
        int lock_flags = MCL_CURRENT | MCL_FUTURE;
#if defined(__linux__)
        rlimit rl{};
        if (getrlimit(RLIMIT_MEMLOCK, &rl) == 0) {
            if (rl.rlim_cur != RLIM_INFINITY && rl.rlim_max == RLIM_INFINITY) {
                rl.rlim_cur = RLIM_INFINITY;
                (void)setrlimit(RLIMIT_MEMLOCK, &rl);
                (void)getrlimit(RLIMIT_MEMLOCK, &rl);
            }
            if (rl.rlim_cur != RLIM_INFINITY) {
                // Avoid starving CUDA/TensorRT UVM reservations when RLIMIT_MEMLOCK is finite.
                lock_flags = MCL_CURRENT;
            }
        }
#endif
        int rc = ::mlockall(lock_flags);
        if (rc != 0 && lock_flags != MCL_CURRENT) {
            errno = 0;
            rc = ::mlockall(MCL_CURRENT);
        }
        if (rc == 0) {
            status_.mlockall_succeeded = true;
            status_.mlockall_errno = 0;
        } else {
            status_.mlockall_succeeded = false;
            status_.mlockall_errno = errno;
        }
    }

    // 2. Request POSIX SCHED_FIFO real-time scheduling priority
    sched_param prev_sp{};
    int prev_pol = 0;
    if (pthread_getschedparam(pthread_self(), &prev_pol, &prev_sp) == 0) {
        prev_sched_policy_ = prev_pol;
        prev_sched_priority_ = prev_sp.sched_priority;
    }

    const int min_prio = sched_get_priority_min(SCHED_FIFO);
    const int max_prio = sched_get_priority_max(SCHED_FIFO);
    sched_param fifo_sp{};
    fifo_sp.sched_priority = std::clamp(
        config_.fifo_priority,
        (min_prio > 0) ? min_prio : 1,
        (max_prio > 0) ? max_prio : 99);

    const int sched_rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &fifo_sp);
    if (sched_rc == 0) {
        status_.sched_fifo_succeeded = true;
        status_.sched_fifo_errno = 0;
        schedule_restored_needed_ = true;
    } else {
        status_.sched_fifo_succeeded = false;
        status_.sched_fifo_errno = sched_rc;
    }

    // 3. Platform CPU core pinning / Real-time Mach time-constraint policy
#if defined(__linux__)
    if (config_.pin_cpu_core >= 0) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(static_cast<size_t>(config_.pin_cpu_core), &cpuset);
        const int aff_rc = pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
        status_.cpu_affinity_succeeded = (aff_rc == 0);
        status_.cpu_affinity_errno = aff_rc;
    }
#elif defined(__APPLE__)
    const int qos_rc = pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    bool mach_tc_ok = false;
    if (config_.enable_time_constraint) {
        const uint64_t period_ticks = ns_to_mach_abs(std::max<uint64_t>(config_.period_ns, 50'000ULL));
        thread_time_constraint_policy_data_t tc{};
        tc.period      = static_cast<uint32_t>(std::min<uint64_t>(period_ticks, 0x7FFFFFFFULL));
        tc.computation = static_cast<uint32_t>(std::clamp<uint64_t>(period_ticks / 2ULL, 1ULL, 0x7FFFFFFFULL));
        tc.constraint  = static_cast<uint32_t>(std::clamp<uint64_t>((period_ticks * 9ULL) / 10ULL, 2ULL, 0x7FFFFFFFULL));
        tc.preemptible = TRUE;

        const thread_port_t mach_thread = pthread_mach_thread_np(pthread_self());
        const kern_return_t kr = thread_policy_set(
            mach_thread,
            THREAD_TIME_CONSTRAINT_POLICY,
            reinterpret_cast<thread_policy_t>(&tc),
            THREAD_TIME_CONSTRAINT_POLICY_COUNT);
        mach_tc_ok = (kr == KERN_SUCCESS);
    }
    status_.qos_or_mach_realtime_succeeded = (qos_rc == 0) || mach_tc_ok;
    if (config_.pin_cpu_core >= 0) {
        thread_affinity_policy_data_t aff{config_.pin_cpu_core + 1};
        const kern_return_t kr = thread_policy_set(
            pthread_mach_thread_np(pthread_self()),
            THREAD_AFFINITY_POLICY,
            reinterpret_cast<thread_policy_t>(&aff),
            THREAD_AFFINITY_POLICY_COUNT);
        status_.cpu_affinity_succeeded = (kr == KERN_SUCCESS);
        status_.cpu_affinity_errno = (kr == KERN_SUCCESS) ? 0 : static_cast<int>(kr);
    }
#endif

    reset_period(config_.period_ns);
    return status_;
}

void RealtimeThreadGuard::reset_period(uint64_t period_ns) noexcept {
    if (period_ns > 0ULL) {
        config_.period_ns = period_ns;
    }
    deadline_initialized_ = false;
    next_deadline_ns_     = 0ULL;
    cycles_executed_      = 0ULL;
    deadline_overruns_    = 0ULL;
    min_jitter_ns_        = std::numeric_limits<uint64_t>::max();
    max_jitter_ns_        = 0ULL;
    sum_jitter_ns_        = 0ULL;
    jitter_samples_ns_.fill(0ULL);
    histogram_us_.fill(0U);
}

uint64_t RealtimeThreadGuard::wait_next_period() noexcept {
    const uint64_t now_before = monotonic_now_ns();
    if (!deadline_initialized_) {
        next_deadline_ns_ = now_before + config_.period_ns;
        deadline_initialized_ = true;
    } else {
        next_deadline_ns_ += config_.period_ns;
    }

    const uint64_t target_ns = next_deadline_ns_;
    if (now_before < target_ns) {
#if defined(__APPLE__)
        const uint64_t target_mach = ns_to_mach_abs(target_ns);
        (void)mach_wait_until(target_mach);
#elif defined(__linux__)
        timespec ts{};
        ts.tv_sec  = static_cast<time_t>(target_ns / 1'000'000'000ULL);
        ts.tv_nsec = static_cast<long>(target_ns % 1'000'000'000ULL);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
        }
#endif
    }

    const uint64_t woke_ns = monotonic_now_ns();
    const uint64_t jitter_ns = (woke_ns >= target_ns) ? (woke_ns - target_ns) : (target_ns - woke_ns);

    if (woke_ns > target_ns + config_.period_ns) {
        ++deadline_overruns_;
        // Re-synchronize absolute deadline grid without cumulative phase drift
        const uint64_t missed_periods = (woke_ns - target_ns) / config_.period_ns;
        next_deadline_ns_ += missed_periods * config_.period_ns;
    }

    const size_t idx = static_cast<size_t>(cycles_executed_ & (kJitterWindowCapacity - 1ULL));
    jitter_samples_ns_[idx] = jitter_ns;
    ++cycles_executed_;

    min_jitter_ns_ = std::min(min_jitter_ns_, jitter_ns);
    max_jitter_ns_ = std::max(max_jitter_ns_, jitter_ns);
    sum_jitter_ns_ += jitter_ns;

    const size_t bucket = static_cast<size_t>(
        std::min<uint64_t>(jitter_ns / 1'000ULL, kHistogramBuckets - 1ULL));
    ++histogram_us_[bucket];

    return jitter_ns;
}

RealtimeJitterStats RealtimeThreadGuard::get_jitter_stats() const noexcept {
    RealtimeJitterStats stats{};
    stats.period_ns = config_.period_ns;
    stats.cycles_executed = cycles_executed_;
    stats.deadline_overruns = deadline_overruns_;
    if (cycles_executed_ == 0ULL) {
        return stats;
    }

    stats.min_jitter_ns = min_jitter_ns_;
    stats.max_jitter_ns = max_jitter_ns_;
    stats.mean_jitter_ns = static_cast<double>(sum_jitter_ns_) / static_cast<double>(cycles_executed_);

    const size_t n = static_cast<size_t>(std::min<uint64_t>(cycles_executed_, kJitterWindowCapacity));
    std::array<uint64_t, kJitterWindowCapacity> scratch{};
    std::copy_n(jitter_samples_ns_.begin(), n, scratch.begin());
    const size_t p99_idx = std::min<size_t>(n - 1U, static_cast<size_t>(0.99 * static_cast<double>(n)));
    std::nth_element(scratch.begin(), scratch.begin() + static_cast<std::ptrdiff_t>(p99_idx),
                     scratch.begin() + static_cast<std::ptrdiff_t>(n));
    stats.p99_jitter_ns = scratch[p99_idx];
    return stats;
}

} // namespace SurgicalCore::Safety
