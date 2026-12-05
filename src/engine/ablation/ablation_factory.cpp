#include "ablation_factory.hpp"
#include "f_theta_compensator.hpp"
#include "galvo_trajectory_planner.hpp"
#include "femtosecond_ablation_simulator.hpp"
#include "closed_loop_controller.hpp"

namespace SurgicalCore::Ablation {

std::unique_ptr<IFThetaCompensator> AblationFactory::create_compensator(
    const FThetaDistortionParams& params) {
    return std::make_unique<FThetaCompensator>(params);
}

std::unique_ptr<IGalvoTrajectoryPlanner> AblationFactory::create_trajectory_planner(
    std::shared_ptr<IFThetaCompensator> compensator) {
    return std::make_unique<GalvoTrajectoryPlanner>(compensator);
}

std::unique_ptr<IFemtosecondAblationSimulator> AblationFactory::create_ablation_simulator() {
    return std::make_unique<FemtosecondAblationSimulator>();
}

std::unique_ptr<IClosedLoopSurgicalController> AblationFactory::create_closed_loop_controller(
    std::shared_ptr<IGalvoTrajectoryPlanner> planner,
    std::shared_ptr<IFemtosecondAblationSimulator> simulator,
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus) {
    return std::make_unique<ClosedLoopSurgicalController>(planner, simulator, fpga_bus);
}

} // namespace SurgicalCore::Ablation
