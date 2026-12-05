#pragma once

#include "ablation_interface.hpp"

namespace SurgicalCore::Ablation {

// Cold Femtosecond Laser Tissue Photodisruption Physics Simulator
class FemtosecondAblationSimulator : public IFemtosecondAblationSimulator {
public:
    FemtosecondAblationSimulator() = default;
    ~FemtosecondAblationSimulator() override = default;

    bool execute_ablation(
        const std::vector<GalvoTrajectoryPoint>& trajectory,
        const LaserParams& laser,
        SurgicalCore::Reconstruction::SVOVolume& volume,
        AblationCrater& out_crater) override;

    // Evaluates Gaussian fluence F(r) and ablation radius
    [[nodiscard]] static float compute_ablation_radius_um(const LaserParams& laser) noexcept;
};

} // namespace SurgicalCore::Ablation
