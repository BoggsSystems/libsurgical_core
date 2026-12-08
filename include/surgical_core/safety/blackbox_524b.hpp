#pragma once

#if __has_include("../detail/blackbox_524b_recorder.hpp")
#include "../detail/blackbox_524b_recorder.hpp"
#else
#include "../../../src/safety/include/blackbox_524b_recorder.hpp"
#endif

namespace SurgicalCore {

using Safety::BlackBox524BFrame;
using Safety::BlackBox524BRecorder;
using Safety::FrozenFaultLedgerEntry;

} // namespace SurgicalCore
