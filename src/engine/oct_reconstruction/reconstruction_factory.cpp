#include "reconstruction_factory.hpp"
#include "cpu_reconstruction_engine.hpp"
#if defined(SURGICAL_CORE_HAS_CUDA_RECON)
#include "cuda_reconstruction_engine.hpp"
#endif

namespace SurgicalCore::Reconstruction {

std::unique_ptr<IOCTReconstructionEngine> ReconstructionFactory::create_engine(
    const ReconstructionParams& params
) {
#if defined(SURGICAL_CORE_HAS_CUDA_RECON)
    if (CUDAReconstructionEngine::is_cuda_device_available()) {
        auto gpu = std::make_unique<CUDAReconstructionEngine>();
        if (gpu->configure(params)) {
            return gpu;
        }
    }
#endif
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
