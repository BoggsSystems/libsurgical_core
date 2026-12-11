#pragma once

#if __has_include("../detail/lab_adapters/openigtlink_driver.hpp")
#include "../detail/lab_adapters/openigtlink_driver.hpp"
#include "../detail/lab_adapters/thorlabs_oct_driver.hpp"
#include "../detail/lab_adapters/verasonics_us_driver.hpp"
#else
#include "../../../src/hal/include/lab_adapters/openigtlink_driver.hpp"
#include "../../../src/hal/include/lab_adapters/thorlabs_oct_driver.hpp"
#include "../../../src/hal/include/lab_adapters/verasonics_us_driver.hpp"
#endif

namespace SurgicalCore {

using HAL::OpenIgtLinkClientConfig;
using HAL::OpenIgtLinkClientDriver;
using HAL::OpenIgtLinkServerConfig;
using HAL::OpenIgtLinkServerSink;
using HAL::SimulatedOpenIgtLinkPeer;
using HAL::SimulatedOpenIgtLinkPeerConfig;
using HAL::ThorlabsOctConfig;
using HAL::ThorlabsOctDriver;
using HAL::ThorlabsSpectralRadarApi;
using HAL::VerasonicsTransportBackend;
using HAL::VerasonicsUsConfig;
using HAL::VerasonicsUsDriver;
using HAL::VerasonicsVantageApi;

} // namespace SurgicalCore
