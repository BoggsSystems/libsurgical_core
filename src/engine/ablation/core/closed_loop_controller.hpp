#pragma once

#include "ablation_interface.hpp"
#include "ai_factory.hpp"
#include "streaming_ai_pipeline.hpp"
#include "registration_factory.hpp"
#include "galvo_trajectory_planner.hpp"
#include "femtosecond_ablation_simulator.hpp"

namespace SurgicalCore::Ablation {

// Master Closed-Loop Controller executing Sense -> Classify -> Act -> Verify
class ClosedLoopSurgicalController : public IClosedLoopSurgicalController {
public:
    ClosedLoopSurgicalController(
        std::shared_ptr<IGalvoTrajectoryPlanner> planner = nullptr,
        std::shared_ptr<IFemtosecondAblationSimulator> simulator = nullptr,
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus = nullptr);
    ~ClosedLoopSurgicalController() override = default;

    void set_fpga_bus(std::shared_ptr<SurgicalCore::HAL::IFPGABus> bus) override { fpga_bus_ = bus; }
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> get_fpga_bus() const override { return fpga_bus_; }
    void set_policy(std::shared_ptr<IAblationPolicy> policy) override { policy_ = std::move(policy); }

    ClosedLoopVerification execute_resection_stage(
        SurgicalCore::Reconstruction::SVOVolume& volume,
        uint32_t stage_index = 1) override;

    ClosedLoopVerification execute_streaming_closed_loop(
        SurgicalCore::Reconstruction::SVOVolume& volume,
        uint32_t kerf_stride_y = 4) override;

private:
    std::shared_ptr<IGalvoTrajectoryPlanner> planner_;
    std::shared_ptr<IFemtosecondAblationSimulator> simulator_;
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus_;
    std::shared_ptr<IAblationPolicy> policy_;
    std::unique_ptr<SurgicalCore::AI::ISegmentationEngine> ai_engine_;
    std::unique_ptr<SurgicalCore::AI::StreamingAIPipeline> streaming_pipeline_;
    std::unique_ptr<SurgicalCore::Registration::ISpatialRegistrationEngine> registration_engine_;
};

} // namespace SurgicalCore::Ablation
