#include "margin_edit_service.hpp"
#include <cmath>
#include <algorithm>

namespace SurgicalCore::Cockpit {

MarginEditService::MarginEditService() {
    // Generate a default circular baseline margin mesh
    const size_t vertex_count = 32;
    baseline_mesh_.vertices.resize(vertex_count);
    baseline_mesh_.indices.resize(vertex_count * 3);

    const float default_radius = 1.0f; // 1.0 mm radius tumor
    safety_floor_radius_mm_ = default_radius;

    for (size_t i = 0; i < vertex_count; ++i) {
        float angle = static_cast<float>(i) * (2.0f * 3.14159265359f / static_cast<float>(vertex_count));
        baseline_mesh_.vertices[i].pos = {
            default_radius * std::cos(angle),
            default_radius * std::sin(angle),
            0.5f // 0.5 mm depth
        };
        baseline_mesh_.vertices[i].normal = { std::cos(angle), std::sin(angle), 0.0f };
        baseline_mesh_.vertices[i].tumor_probability = 0.95f;
    }
    active_mesh_ = baseline_mesh_;
}

void MarginEditService::set_baseline_margin(const SurgicalCore::AI::MarginMesh& mesh) {
    std::lock_guard<std::mutex> lock(mutex_);
    baseline_mesh_ = mesh;
    active_mesh_ = mesh;
    safety_floor_radius_mm_ = compute_mesh_radius();
    floor_violated_ = false;
}

SurgicalCore::AI::MarginMesh MarginEditService::get_active_margin() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_mesh_;
}

float MarginEditService::compute_mesh_radius() const {
    if (active_mesh_.vertices.empty()) return 0.5f;
    float max_r = 0.0f;
    for (const auto& v : active_mesh_.vertices) {
        float r = std::sqrt(v.pos.x * v.pos.x + v.pos.y * v.pos.y);
        max_r = std::max(max_r, r);
    }
    return max_r;
}

bool MarginEditService::process_stylus_event(const StylusEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (event.tool != StylusToolMode::MARGIN_PUSH_PULL) {
        return true;
    }

    if (event.action != StylusAction::DRAG && event.action != StylusAction::TOUCH_DOWN) {
        return true;
    }

    // Hit test: Find closest vertex on active_mesh_
    if (active_mesh_.vertices.empty()) return false;

    size_t closest_idx = 0;
    float min_dist_sq = 1e9f;
    for (size_t i = 0; i < active_mesh_.vertices.size(); ++i) {
        float dx = active_mesh_.vertices[i].pos.x - event.hit_world_mm.x_mm;
        float dy = active_mesh_.vertices[i].pos.y - event.hit_world_mm.y_mm;
        float dist_sq = dx * dx + dy * dy;
        if (dist_sq < min_dist_sq) {
            min_dist_sq = dist_sq;
            closest_idx = i;
        }
    }

    // INVIOLABLE SAFETY FLOOR RULE:
    // Proposed displacement must not pull vertex closer to center than baseline tumor boundary
    float target_r = std::sqrt(event.hit_world_mm.x_mm * event.hit_world_mm.x_mm +
                               event.hit_world_mm.y_mm * event.hit_world_mm.y_mm);

    const float floor_threshold = safety_floor_radius_mm_ * 0.99f; // Allow max 1% numerical tolerance
    if (target_r < floor_threshold) {
        // REJECT edit: Cannot cut into tumor core!
        floor_violated_ = true;
        return false;
    }

    floor_violated_ = false;
    // Move closest vertex outward towards stylus hit point
    active_mesh_.vertices[closest_idx].pos.x = event.hit_world_mm.x_mm;
    active_mesh_.vertices[closest_idx].pos.y = event.hit_world_mm.y_mm;
    return true;
}

void MarginEditService::expand_margin_cuff(float extra_margin_mm) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < active_mesh_.vertices.size(); ++i) {
        float r = std::sqrt(active_mesh_.vertices[i].pos.x * active_mesh_.vertices[i].pos.x +
                            active_mesh_.vertices[i].pos.y * active_mesh_.vertices[i].pos.y);
        if (r > 1e-4f) {
            float scale = (r + extra_margin_mm) / r;
            active_mesh_.vertices[i].pos.x *= scale;
            active_mesh_.vertices[i].pos.y *= scale;
        }
    }
    floor_violated_ = false;
}

bool MarginEditService::is_floor_constraint_violated() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return floor_violated_;
}

float MarginEditService::calculate_margin_area_mm2() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    float r = compute_mesh_radius();
    return 3.14159265359f * r * r;
}

} // namespace SurgicalCore::Cockpit
