#include "viewport_sync_service.hpp"

namespace SurgicalCore::Cockpit {

ViewportSyncService::ViewportSyncService() {
    for (size_t i = 0; i < 4; ++i) {
        viewports_[i].id = static_cast<ViewportId>(i);
        viewports_[i].crosshair_pos_mm = crosshair_pos_mm_;
        viewports_[i].slice_depth_mm = 0.5f;
        viewports_[i].palette = ColorPalette::DIGITAL_HE;
    }
}

void ViewportSyncService::set_viewport_config(ViewportId id, const ViewportConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    const size_t idx = static_cast<size_t>(id);
    if (idx < 4) {
        viewports_[idx] = config;
    }
}

ViewportConfig ViewportSyncService::get_viewport_config(ViewportId id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const size_t idx = static_cast<size_t>(id);
    if (idx < 4) {
        return viewports_[idx];
    }
    return ViewportConfig{};
}

void ViewportSyncService::set_crosshair_position(const Point3D& pos_mm) {
    std::lock_guard<std::mutex> lock(mutex_);
    crosshair_pos_mm_ = pos_mm;
    for (auto& vp : viewports_) {
        vp.crosshair_pos_mm = pos_mm;
        vp.slice_depth_mm = pos_mm.z_mm;
    }
}

Point3D ViewportSyncService::get_crosshair_position() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return crosshair_pos_mm_;
}

void ViewportSyncService::set_slice_depth(float depth_mm) {
    std::lock_guard<std::mutex> lock(mutex_);
    crosshair_pos_mm_.z_mm = depth_mm;
    for (auto& vp : viewports_) {
        vp.crosshair_pos_mm.z_mm = depth_mm;
        vp.slice_depth_mm = depth_mm;
    }
}

float ViewportSyncService::get_slice_depth() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return crosshair_pos_mm_.z_mm;
}

void ViewportSyncService::set_color_palette(ColorPalette palette) {
    std::lock_guard<std::mutex> lock(mutex_);
    active_palette_ = palette;
    for (auto& vp : viewports_) {
        vp.palette = palette;
    }
}

ColorPalette ViewportSyncService::get_color_palette() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_palette_;
}

} // namespace SurgicalCore::Cockpit
