#pragma once

#include "tissue_model.hpp"
#include <memory>
#include <cmath>

namespace SurgicalCore::Simulation {

struct SkinConfig {
    float stratum_corneum_thickness_um{15.0f};
    float epidermis_thickness_mean_um{75.0f};
    float rete_ridge_amplitude_um{25.0f};
    float rete_ridge_freq_x{0.04f}; // cycles per micron
    float rete_ridge_freq_y{0.03f};
    float papillary_dermis_thickness_um{150.0f};
};

class ITissueBuilder {
public:
    virtual ~ITissueBuilder() = default;
    virtual void build(TissueVolume& volume) = 0;
};

class NormalSkinBuilder : public ITissueBuilder {
public:
    explicit NormalSkinBuilder(SkinConfig config = {}) : config_(config) {}
    void build(TissueVolume& volume) override;

private:
    SkinConfig config_;
};

class AdnexalFeatureDecorator : public ITissueBuilder {
public:
    explicit AdnexalFeatureDecorator(
        std::unique_ptr<ITissueBuilder> base_builder,
        uint32_t num_follicles = 2,
        uint32_t num_sebaceous_glands = 3
    ) : base_builder_(std::move(base_builder)),
        num_follicles_(num_follicles),
        num_sebaceous_glands_(num_sebaceous_glands) {}

    void build(TissueVolume& volume) override;

private:
    std::unique_ptr<ITissueBuilder> base_builder_;
    uint32_t num_follicles_;
    uint32_t num_sebaceous_glands_;

    void embed_hair_follicle(TissueVolume& volume, float center_x_um, float center_y_um);
    void embed_sebaceous_gland(TissueVolume& volume, float center_x_um, float center_y_um, float center_z_um);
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

    void inject_lymphocyte_cluster(TissueVolume& volume, float center_x_um, float center_y_um, float center_z_um, float radius_um);
};

} // namespace SurgicalCore::Simulation
