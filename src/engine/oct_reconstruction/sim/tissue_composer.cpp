#include "tissue_composer.hpp"

namespace SurgicalCore::Simulation {

TissueVolume TissueComposer::generate_phantom(const PhantomRecipe& recipe) {
    TissueVolume volume(
        recipe.width_voxels,
        recipe.height_voxels,
        recipe.depth_voxels,
        recipe.voxel_pitch_um
    );

    // 1. Build normal base layered tissue
    std::unique_ptr<ITissueBuilder> builder =
        std::make_unique<LayeredTissueBuilder>(recipe.tissue_config);

    // 2. Decorate with benign ductal/glandular structures if requested
    if (recipe.include_tubular_ducts || recipe.include_lobular_glands) {
        builder = std::make_unique<BenignStructureDecorator>(
            std::move(builder),
            recipe.include_tubular_ducts ? 2 : 0,
            recipe.include_lobular_glands ? 3 : 0
        );
    }

    // 3. Decorate with peritumoral inflammation if requested
    if (recipe.include_inflammation) {
        builder = std::make_unique<InflammationDecorator>(std::move(builder), 4);
    }

    // Execute structural builder
    builder->build(volume);

    // 4. Inject malignant lesion
    std::unique_ptr<ITumorGenerator> tumor_gen;
    switch (recipe.tumor_type) {
        case TumorType::SOLID_NODULAR:
            tumor_gen = std::make_unique<SolidNodularGenerator>();
            break;
        case TumorType::INFILTRATIVE_STRANDS:
            tumor_gen = std::make_unique<InfiltrativeStrandGenerator>();
            break;
        case TumorType::INVASIVE_NESTS:
            tumor_gen = std::make_unique<InvasiveNestGenerator>();
            break;
        case TumorType::SUPERFICIAL_SPREAD:
            tumor_gen = std::make_unique<SuperficialSpreadGenerator>();
            break;
        case TumorType::NONE:
        default:
            break;
    }

    if (tumor_gen) {
        Vec3f effective_center = recipe.tumor_center_um;
        const float max_x_um = volume.width() * volume.pitch_um().x;
        const float max_y_um = volume.height() * volume.pitch_um().y;
        const float max_z_um = volume.depth() * volume.pitch_um().z;

        if (effective_center.x >= max_x_um || effective_center.y >= max_y_um || effective_center.z >= max_z_um) {
            effective_center = {max_x_um * 0.5f, max_y_um * 0.5f, max_z_um * 0.5f};
        }
        const float effective_radius = std::min(recipe.tumor_radius_um, max_x_um * 0.35f);
        tumor_gen->inject_lesion(volume, effective_center, effective_radius);
    }

    return volume;
}

} // namespace SurgicalCore::Simulation
