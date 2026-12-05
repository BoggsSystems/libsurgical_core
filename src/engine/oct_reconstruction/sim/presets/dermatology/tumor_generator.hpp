#pragma once

#include "tissue_model.hpp"
#include <memory>

namespace SurgicalCore::Simulation {

class ITumorGenerator {
public:
    virtual ~ITumorGenerator() = default;
    virtual void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) = 0;
};

// 1. Nodular Basal Cell Carcinoma (BCC)
class NodularBCCGenerator : public ITumorGenerator {
public:
    explicit NodularBCCGenerator(
        float palisading_depth_um = 6.0f,
        float cleft_thickness_um = 4.0f
    ) : palisading_depth_um_(palisading_depth_um), cleft_thickness_um_(cleft_thickness_um) {}

    void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) override;

private:
    float palisading_depth_um_;
    float cleft_thickness_um_;
};

// 2. Infiltrative / Sclerosing Morpheaform BCC
class InfiltrativeBCCGenerator : public ITumorGenerator {
public:
    explicit InfiltrativeBCCGenerator(
        uint32_t num_strands = 8,
        float max_strand_radius_um = 12.0f
    ) : num_strands_(num_strands), max_strand_radius_um_(max_strand_radius_um) {}

    void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) override;

private:
    uint32_t num_strands_;
    float max_strand_radius_um_;
};

// 3. Squamous Cell Carcinoma (SCC)
class SCCGenerator : public ITumorGenerator {
public:
    explicit SCCGenerator(
        uint32_t num_keratin_pearls = 3
    ) : num_keratin_pearls_(num_keratin_pearls) {}

    void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) override;

private:
    uint32_t num_keratin_pearls_;
};

// 4. Melanoma In Situ (MIS)
class MelanomaInSituGenerator : public ITumorGenerator {
public:
    explicit MelanomaInSituGenerator(
        float pagetoid_spread_radius_um = 180.0f
    ) : pagetoid_spread_radius_um_(pagetoid_spread_radius_um) {}

    void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) override;

private:
    float pagetoid_spread_radius_um_;
};

} // namespace SurgicalCore::Simulation
