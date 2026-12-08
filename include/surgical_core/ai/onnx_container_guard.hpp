#pragma once

#if __has_include("../detail/onnx_container_guard.hpp")
#include "../detail/onnx_container_guard.hpp"
#else
#include "../../../src/ai/include/onnx_container_guard.hpp"
#endif

namespace SurgicalCore {

using AI::ExecutionTargetMode;
using AI::OnnxContainerGuard;
using AI::OnnxContainerManifest;

} // namespace SurgicalCore
