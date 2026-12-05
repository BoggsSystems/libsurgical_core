#pragma once

#include "cockpit_services.hpp"
#include <mutex>
#include <array>

namespace SurgicalCore::Cockpit {

class ViewportSyncService : public IViewportSyncService {
public:
    ViewportSyncService();
    ~ViewportSyncService() override = default;

    void set_viewport_config(ViewportId id, const ViewportConfig& config) override;
    [[nodiscard]] ViewportConfig get_viewport_config(ViewportId id) const override;

    void set_crosshair_position(const Point3D& pos_mm) override;
    [[nodiscard]] Point3D get_crosshair_position() const noexcept override;

    void set_slice_depth(float depth_mm) override;
    [[nodiscard]] float get_slice_depth() const noexcept override;

    void set_color_palette(ColorPalette palette) override;
    [[nodiscard]] ColorPalette get_color_palette() const noexcept override;

private:
    mutable std::mutex mutex_;
    std::array<ViewportConfig, 4> viewports_;
    Point3D crosshair_pos_mm_{0.0f, 0.0f, 0.5f};
    ColorPalette active_palette_{ColorPalette::DIGITAL_HE};
};

} // namespace SurgicalCore::Cockpit
