#pragma once

#include "registration_types.hpp"
#include <vector>

namespace SurgicalCore::Registration {

class HandEyeCalibrator {
public:
    HandEyeCalibrator() = default;

    // Solves the classical AX = XB equation for rigid hand-eye alignment (Tsai-Lenz / Park-Martin)
    // A_motions: relative 4x4 motions of the overhead tracking camera
    // B_motions: relative 4x4 motions of the OCT probe / galvo laser head
    [[nodiscard]] HandEyeCalibrationResult solve_hand_eye(
        const std::vector<Matrix4x4f>& A_motions,
        const std::vector<Matrix4x4f>& B_motions) const;

    // Evaluates residual transformation error || A * X - X * B ||
    [[nodiscard]] float compute_consistency_error(
        const Matrix4x4f& A,
        const Matrix4x4f& B,
        const Matrix4x4f& X) const;
};

} // namespace SurgicalCore::Registration
