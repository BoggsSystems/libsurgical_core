#pragma once

#include "registration_interface.hpp"

#include <memory>

namespace SurgicalCore::Registration {

class RegistrationFactory {
public:
    [[nodiscard]] static std::unique_ptr<ISpatialRegistrationEngine> create_engine();

    [[nodiscard]] static std::unique_ptr<IStereoTriangulator> create_triangulator(
        const StereoCalibrationParams& params = StereoCalibrationParams{});

    [[nodiscard]] static std::unique_ptr<IRigidMatrixSolver> create_rigid_solver();

    [[nodiscard]] static std::unique_ptr<INonRigidDeformationSolver> create_deformation_solver();

    [[nodiscard]] static std::unique_ptr<ICoordinateTransformer> create_coordinate_transformer();
};

} // namespace SurgicalCore::Registration
