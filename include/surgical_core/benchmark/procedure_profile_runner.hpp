#pragma once

#if __has_include("../detail/procedure_profile_runner.hpp")
#include "../detail/procedure_profile_runner.hpp"
#else
#include "../../../src/benchmark/include/procedure_profile_runner.hpp"
#endif

namespace SurgicalCore {

using Benchmark::ArmingValidationReport;
using Benchmark::HazardScenario;
using Benchmark::HazardVerificationResult;
using Benchmark::ProcedureProfileRunner;
using Benchmark::ProfileActuatorPhyConfig;
using Benchmark::ProfileAiContainerConfig;
using Benchmark::ProfileFpgaSafetyConfig;
using Benchmark::ProfileSensorSlotConfig;
using Benchmark::SteadyStateBenchmarkMetrics;
using Benchmark::WorkstationProfileConfig;

} // namespace SurgicalCore
