#pragma once

#include "tissue_model.hpp"
#include "procedural_tissue.hpp"
#include "pathology_generator.hpp"
#include <memory>
#include <vector>

namespace SurgicalCore::Simulation {

enum class TumorType : uint8_t {
    NONE = 0,
    SOLID_NODULAR = 1,
    INFILTRATIVE_STRANDS = 2,
    INVASIVE_NESTS = 3,
    SUPERFICIAL_SPREAD = 4
};

struct PhantomRecipe {
    uint32_t width_voxels{512};
    uint32_t height_voxels{512};
    uint32_t depth_voxels{256};
    Vec3f voxel_pitch_um{1.2f, 1.2f, 1.2f};

    LayeredTissueConfig tissue_config{};

    TumorType tumor_type{TumorType::INFILTRATIVE_STRANDS};
    Vec3f tumor_center_um{300.0f, 300.0f, 160.0f};
    float tumor_radius_um{150.0f};

    bool include_tubular_ducts{true};
    bool include_lobular_glands{true};
    bool include_inflammation{true};
};

class TissueComposer {
public:
    TissueComposer() = default;

    [[nodiscard]] TissueVolume generate_phantom(const PhantomRecipe& recipe);
};

} // namespace SurgicalCore::Simulation
