#pragma once

#define SURGICAL_CORE_VERSION_MAJOR 1
#define SURGICAL_CORE_VERSION_MINOR 0
#define SURGICAL_CORE_VERSION_PATCH 0
#define SURGICAL_CORE_VERSION "1.0.0"

namespace SurgicalCore {

inline constexpr int kVersionMajor = SURGICAL_CORE_VERSION_MAJOR;
inline constexpr int kVersionMinor = SURGICAL_CORE_VERSION_MINOR;
inline constexpr int kVersionPatch = SURGICAL_CORE_VERSION_PATCH;
inline constexpr const char* kVersionString = SURGICAL_CORE_VERSION;

} // namespace SurgicalCore
