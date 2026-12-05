#pragma once

#include "cockpit_services.hpp"
#include <mutex>

namespace SurgicalCore::Cockpit {

class MarginEditService : public IMarginEditService {
public:
    MarginEditService();
    ~MarginEditService() override = default;

    void set_baseline_margin(const SurgicalCore::AI::MarginMesh& mesh) override;
    [[nodiscard]] SurgicalCore::AI::MarginMesh get_active_margin() const override;

    bool process_stylus_event(const StylusEvent& event) override;

    void expand_margin_cuff(float extra_margin_mm) override;

    [[nodiscard]] bool is_floor_constraint_violated() const noexcept override;
    [[nodiscard]] float calculate_margin_area_mm2() const noexcept override;

private:
    mutable std::mutex mutex_;
    SurgicalCore::AI::MarginMesh baseline_mesh_{};
    SurgicalCore::AI::MarginMesh active_mesh_{};
    float safety_floor_radius_mm_{0.5f};
    bool floor_violated_{false};

    float compute_mesh_radius() const;
};

} // namespace SurgicalCore::Cockpit
