#pragma once

#if __has_include("../detail/hal_driver_registry.hpp")
#include "../detail/hal_driver_registry.hpp"
#else
#include "../../../src/hal/include/hal_driver_registry.hpp"
#endif

namespace SurgicalCore {

using HAL::HalDriverRegistry;
using HAL::JsonConfigParser;

} // namespace SurgicalCore
