#pragma once

#include "tissue_model.hpp"
#include <cmath>
#include <memory>

namespace SurgicalCore::Simulation {

struct LayeredTissueConfig {
    float surface_layer_thickness_um{15.0f};
    float epithelium_thickness_mean_um{75.0f};
    float basement_undulation_amplitude_um{25.0f};
    float basement_undulation_period_um{157.08f};
    float subsurface_stroma_thickness_um{150.0f};
};

class ITissueBuilder {
public:
    virtual ~ITissueBuilder() = default;
    virtual void build(TissueVolume& volume) = 0;
};

class LayeredTissueBuilder : public ITissueBuilder {
public:
    explicit LayeredTissueBuilder(LayeredTissueConfig config = {}) : config_(config) {}
    void build(TissueVolume& volume) override;

private:
    LayeredTissueConfig config_;
};

class BenignStructureDecorator : public ITissueBuilder {
public:
    explicit BenignStructureDecorator(
        std::unique_ptr<ITissueBuilder> base_builder,
        uint32_t num_tubular_ducts = 2,
        uint32_t num_lobular_glands = 3
    ) : base_builder_(std::move(base_builder)),
        num_tubular_ducts_(num_tubular_ducts),
        num_lobular_glands_(num_lobular_glands) {}

    void build(TissueVolume& volume) override;

    void embed_tubular_duct(TissueVolume& volume, float center_x_um, float center_y_um);
    void embed_lobular_gland(TissueVolume& volume, float center_x_um, float center_y_um, float center_z_um);

private:
    std::unique_ptr<ITissueBuilder> base_builder_;
    uint32_t num_tubular_ducts_;
    uint32_t num_lobular_glands_;
};

class InflammationDecorator : public ITissueBuilder {
public:
    explicit InflammationDecorator(
        std::unique_ptr<ITissueBuilder> base_builder,
        uint32_t num_clusters = 4
    ) : base_builder_(std::move(base_builder)), num_clusters_(num_clusters) {}

    void build(TissueVolume& volume) override;

private:
    std::unique_ptr<ITissueBuilder> base_builder_;
    uint32_t num_clusters_;

    void inject_inflammatory_cluster(
        TissueVolume& volume,
        float center_x_um,
        float center_y_um,
        float center_z_um,
        float radius_um
    );
};

} // namespace SurgicalCore::Simulation
