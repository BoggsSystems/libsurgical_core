#include "reconstruction_factory.hpp"
#include "cpu_reconstruction_engine.hpp"

namespace SurgicalCore::Reconstruction {

std::unique_ptr<IOCTReconstructionEngine> ReconstructionFactory::create_engine(
    const ReconstructionParams& params
) {
    // In production builds with CUDA enabled, this can instantiate CUDAReconstructionEngine.
    // For high-speed portable builds, it instantiates the optimized SIMD CPU engine.
    return std::make_unique<CPUReconstructionEngine>(params);
}

std::unique_ptr<SVOBuilder> ReconstructionFactory::create_svo_builder(
    uint32_t width,
    uint32_t height,
    uint32_t depth,
    Vec3f pitch
) {
    return std::make_unique<SVOBuilder>(width, height, depth, pitch);
}

} // namespace SurgicalCore::Reconstruction
