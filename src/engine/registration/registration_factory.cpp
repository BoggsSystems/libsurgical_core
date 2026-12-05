#include "registration_factory.hpp"
#include "spatial_registration_engine.hpp"
#include "stereo_triangulator.hpp"
#include "rigid_matrix_solver.hpp"
#include "biomechanical_deformation_solver.hpp"
#include "coordinate_transformer.hpp"

namespace SurgicalCore::Registration {

std::unique_ptr<ISpatialRegistrationEngine> RegistrationFactory::create_engine() {
    return std::make_unique<SpatialRegistrationEngine>();
}

std::unique_ptr<IStereoTriangulator> RegistrationFactory::create_triangulator(
    const StereoCalibrationParams& params) {
    return std::make_unique<StereoTriangulator>(params);
}

std::unique_ptr<IRigidMatrixSolver> RegistrationFactory::create_rigid_solver() {
    return std::make_unique<RigidMatrixSolver>();
}

std::unique_ptr<INonRigidDeformationSolver> RegistrationFactory::create_deformation_solver() {
    return std::make_unique<BiomechanicalDeformationSolver>();
}

std::unique_ptr<ICoordinateTransformer> RegistrationFactory::create_coordinate_transformer() {
    return std::make_unique<CoordinateTransformer>();
}

} // namespace SurgicalCore::Registration
