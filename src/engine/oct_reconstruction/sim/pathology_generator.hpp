#pragma once

#include "tissue_model.hpp"
#include <memory>

namespace SurgicalCore::Simulation {

class ITumorGenerator {
public:
    virtual ~ITumorGenerator() = default;
    virtual void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) = 0;
};

// 1. Circumscribed solid nodular neoplasm with peripheral cellular polarity and stromal clefting
class SolidNodularGenerator : public ITumorGenerator {
public:
    explicit SolidNodularGenerator(
        float rim_depth_um = 6.0f,
        float cleft_thickness_um = 4.0f
    ) : rim_depth_um_(rim_depth_um), cleft_thickness_um_(cleft_thickness_um) {}

    void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) override;

private:
    float rim_depth_um_;
    float cleft_thickness_um_;
};

// 2. Infiltrative / desmoplastic lesion with radiating narrow cellular strands
class InfiltrativeStrandGenerator : public ITumorGenerator {
public:
    explicit InfiltrativeStrandGenerator(
        uint32_t num_strands = 8,
        float max_strand_radius_um = 12.0f
    ) : num_strands_(num_strands), max_strand_radius_um_(max_strand_radius_um) {}

    void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) override;

private:
    uint32_t num_strands_;
    float max_strand_radius_um_;
};

// 3. Invasive tumor nest containing concentric hyper-reflective dense foci
class InvasiveNestGenerator : public ITumorGenerator {
public:
    explicit InvasiveNestGenerator(
        uint32_t num_dense_foci = 3
    ) : num_dense_foci_(num_dense_foci) {}

    void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) override;

private:
    uint32_t num_dense_foci_;
};

// 4. Superficial intraepithelial spread of atypical hyper-reflective cells
class SuperficialSpreadGenerator : public ITumorGenerator {
public:
    explicit SuperficialSpreadGenerator(
        float lateral_spread_radius_um = 180.0f
    ) : lateral_spread_radius_um_(lateral_spread_radius_um) {}

    void inject_lesion(TissueVolume& volume, Vec3f center_um, float radius_um) override;

private:
    float lateral_spread_radius_um_;
};

} // namespace SurgicalCore::Simulation
