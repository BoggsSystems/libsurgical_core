#pragma once

#include "ablation_interface.hpp"

#include <memory>

namespace SurgicalCore::Ablation {

class AblationFactory {
public:
    [[nodiscard]] static std::unique_ptr<IFThetaCompensator> create_compensator(
        const FThetaDistortionParams& params = FThetaDistortionParams{});

    [[nodiscard]] static std::unique_ptr<IGalvoTrajectoryPlanner> create_trajectory_planner(
        std::shared_ptr<IFThetaCompensator> compensator = nullptr);

    [[nodiscard]] static std::unique_ptr<IFemtosecondAblationSimulator> create_ablation_simulator();

    [[nodiscard]] static std::unique_ptr<IClosedLoopSurgicalController> create_closed_loop_controller(
        std::shared_ptr<IGalvoTrajectoryPlanner> planner = nullptr,
        std::shared_ptr<IFemtosecondAblationSimulator> simulator = nullptr,
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus = nullptr);
};

} // namespace SurgicalCore::Ablation
