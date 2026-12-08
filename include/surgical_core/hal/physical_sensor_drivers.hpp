#pragma once

#if __has_include("../detail/physical_sensor_drivers.hpp")
#include "../detail/physical_sensor_drivers.hpp"
#else
#include "../../../src/hal/include/physical_sensor_drivers.hpp"
#endif

namespace SurgicalCore {

using HAL::GmslCameraDriverConfig;
using HAL::GmslShmControlHeader;
using HAL::GmslShmSlotDescriptor;
using HAL::GmslTransportBackend;
using HAL::SensorFramePacket;
using HAL::ShmOrV4l2GmslCameraDriver;
using HAL::Udp10GbeDriverConfig;
using HAL::Udp10GbePacketHeader;
using HAL::Udp10GbeSensorDriver;
using HAL::UdpTrackerForceBioConfig;
using HAL::UdpTrackerForceBioDriver;
using HAL::UdpTrackerForceBioPacket;

} // namespace SurgicalCore
