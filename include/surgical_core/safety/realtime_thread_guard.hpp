#pragma once

#if __has_include("../detail/realtime_thread_guard.hpp")
#include "../detail/realtime_thread_guard.hpp"
#else
#include "../../../src/safety/include/realtime_thread_guard.hpp"
#endif

namespace SurgicalCore {

using Safety::RealtimeCapabilityStatus;
using Safety::RealtimeJitterStats;
using Safety::RealtimeThreadConfig;
using Safety::RealtimeThreadGuard;

} // namespace SurgicalCore
