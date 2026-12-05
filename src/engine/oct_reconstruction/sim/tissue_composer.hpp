#pragma once

#include "tissue_model.hpp"
#include "procedural_skin.hpp"
#include "tumor_generator.hpp"
#include <memory>
#include <vector>

namespace SurgicalCore::Simulation {

enum class TumorType : uint8_t {
    NONE = 0,
    BCC_NODULAR = 1,
    BCC_INFILTRATIVE = 2,
    SCC_INVASIVE = 3,
    MELANOMA_IN_SITU = 4
};

struct PhantomRecipe {
    uint32_t width_voxels{512};
    uint32_t height_voxels{512};
    uint32_t depth_voxels{256};
    Vec3f voxel_pitch_um{1.2f, 1.2f, 1.2f};

    TumorType tumor_type{TumorType::BCC_INFILTRATIVE};
    Vec3f tumor_center_um{300.0f, 300.0f, 160.0f};
    float tumor_radius_um{150.0f};

    bool include_hair_follicles{true};
    bool include_sebaceous_glands{true};
    bool include_inflammation{true};
};

class TissueComposer {
public:
    TissueComposer() = default;

    [[nodiscard]] TissueVolume generate_phantom(const PhantomRecipe& recipe);
};

} // namespace SurgicalCore::Simulation
