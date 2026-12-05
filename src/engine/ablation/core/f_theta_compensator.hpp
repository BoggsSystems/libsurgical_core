#pragma once

#include "ablation_interface.hpp"

namespace SurgicalCore::Ablation {

// F-Theta Scan Lens Distortion and XY2-100 16-bit DAC Word Compensator
class FThetaCompensator : public IFThetaCompensator {
public:
    explicit FThetaCompensator(FThetaDistortionParams params = FThetaDistortionParams{});
    ~FThetaCompensator() override = default;

    void set_parameters(const FThetaDistortionParams& params) override;
    [[nodiscard]] FThetaDistortionParams get_parameters() const noexcept override;

    bool forward_compensate(
        float x_mm, float y_mm,
        int16_t& galvo_x_counts, int16_t& galvo_y_counts) const override;

    bool inverse_compensate(
        int16_t galvo_x_counts, int16_t galvo_y_counts,
        float& x_mm, float& y_mm) const override;

private:
    FThetaDistortionParams params_;
};

} // namespace SurgicalCore::Ablation
