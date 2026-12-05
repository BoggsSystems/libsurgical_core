#pragma once

#include "reconstruction_interface.hpp"
#include "svo_builder.hpp"
#include <memory>

namespace SurgicalCore::Reconstruction {

class ReconstructionFactory {
public:
    static std::unique_ptr<IOCTReconstructionEngine> create_engine(
        const ReconstructionParams& params = {}
    );

    static std::unique_ptr<SVOBuilder> create_svo_builder(
        uint32_t width,
        uint32_t height,
        uint32_t depth,
        Vec3f pitch = {1.2f, 1.2f, 1.2f}
    );
};

} // namespace SurgicalCore::Reconstruction
