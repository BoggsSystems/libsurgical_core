#pragma once

#if __has_include("../detail/sensor_driver_interface.hpp")
#include "../detail/sensor_driver_interface.hpp"
#include "../detail/sensor_multiplexer_ring.hpp"
#else
#include "../../../src/hal/include/sensor_driver_interface.hpp"
#include "../../../src/hal/virtual/sensor_multiplexer_ring.hpp"
#endif

namespace SurgicalCore {

using HAL::FusedMultimodalSnapshot;
using HAL::ISensorDriver;
using HAL::IVirtualSensorTwin;
using HAL::SensorDType;
using HAL::SensorFrameHeader;
using HAL::SensorModality;
using HAL::SensorMultiplexerRing;

} // namespace SurgicalCore
