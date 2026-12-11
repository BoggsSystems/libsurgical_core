#pragma once

#if __has_include("../detail/telemetry_sink_interface.hpp")
#include "../detail/telemetry_sink_interface.hpp"
#else
#include "../../../src/hal/include/telemetry_sink_interface.hpp"
#endif

namespace SurgicalCore {

using HAL::ITelemetrySink;
using HAL::TelemetryImageSlicePacket;
using HAL::TelemetryStatusPacket;
using HAL::TelemetryTransformPacket;

} // namespace SurgicalCore
