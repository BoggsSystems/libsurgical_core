#include "mpr_slice_image_provider.hpp"

#include <QColor>
#include <QPainter>
#include <QPen>
#include <QUrlQuery>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

#include "multimodal_sensor_twins.hpp"

namespace SurgicalCore::Cockpit {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kCubeSpanUm = MprSliceImageProvider::kVolumeDim * MprSliceImageProvider::kVoxelPitchUm; // 1000.0f
constexpr float kCubeHalfUm = kCubeSpanUm * 0.5f;                                                       // 500.0f
// For fov_y = 45.0 deg, D = 500 / tan(22.5 deg) = 1207.10678f maps [0..1000] um onto full viewport
constexpr float kOrthoFovDeg = 45.0f;
constexpr float kOrthoCamDistUm = 1207.1068f;

[[nodiscard]] size_t flatIndex(uint32_t x, uint32_t y, uint32_t z) noexcept {
    constexpr size_t dim = MprSliceImageProvider::kVolumeDim;
    return (static_cast<size_t>(z) * dim + static_cast<size_t>(y)) * dim + static_cast<size_t>(x);
}

[[nodiscard]] float mapNormalizedToReflectivityDb(float norm_val) noexcept {
    if (norm_val <= 0.08f) {
        return 14.0f; // Below 22 dB raymarcher air threshold -> transparent coupling medium
    }
    if (norm_val >= 0.93f) {
        return 84.0f; // Critical d_SDF anatomical safety floor
    }
    if (norm_val >= 0.72f) {
        return 63.0f + (norm_val - 0.72f) * 90.0f; // Malignant tumor / hotspot (63..82 dB)
    }
    return 33.0f + (norm_val - 0.08f) * 34.0f; // Healthy stratified stroma / parenchyma (33..55 dB)
}

} // namespace

MprSliceImageProvider::MprSliceImageProvider(const std::string& initial_profile)
    : QQuickImageProvider(QQuickImageProvider::Image),
      volume_(kVolumeDim,
              kVolumeDim,
              kVolumeDim,
              SurgicalCore::Reconstruction::Vec3f{kVoxelPitchUm, kVoxelPitchUm, kVoxelPitchUm}),
      raw_norm_voxels_(static_cast<size_t>(kVolumeDim) * kVolumeDim * kVolumeDim, 0.0f) {
    std::lock_guard<std::mutex> lock(mutex_);
    rebuildPhantomLocked(initial_profile);
}

void MprSliceImageProvider::setActiveProfile(const std::string& profile_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (profile_id == active_profile_id_) {
        return;
    }
    rebuildPhantomLocked(profile_id);
}

std::string MprSliceImageProvider::activeProfile() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_profile_id_;
}

void MprSliceImageProvider::setSlicePositions(
    float axial_z_norm,
    float coronal_y_norm,
    float sagittal_x_norm) {
    std::lock_guard<std::mutex> lock(mutex_);
    axial_z_norm_ = std::clamp(axial_z_norm, 0.08f, 0.92f);
    coronal_y_norm_ = std::clamp(coronal_y_norm, 0.08f, 0.92f);
    sagittal_x_norm_ = std::clamp(sagittal_x_norm, 0.08f, 0.92f);
}

void MprSliceImageProvider::setProjectionAngles(float rot_x_deg, float rot_y_deg) {
    std::lock_guard<std::mutex> lock(mutex_);
    rot_x_deg_ = std::clamp(rot_x_deg, -85.0f, 85.0f);
    rot_y_deg_ = rot_y_deg;
}

void MprSliceImageProvider::setSafetyFloorBreached(bool breached) {
    std::lock_guard<std::mutex> lock(mutex_);
    safety_floor_breached_ = breached;
}

void MprSliceImageProvider::rebuildPhantomLocked(const std::string& profile_id) {
    active_profile_id_ = profile_id.empty() ? "oct_laser_microablation" : profile_id;

    std::unique_ptr<SurgicalCore::HAL::VirtualSensorTwinBase> twin;
    if (active_profile_id_.find("ultrasound") != std::string::npos ||
        active_profile_id_.find("hifu") != std::string::npos) {
        twin = std::make_unique<SurgicalCore::HAL::Ultrasound3DSensorTwin>();
        color_mode_ = SurgicalCore::Renderer::PseudocolorMode::OCT_GRAYSCALE;
        axial_z_norm_ = 0.39f;   // z ~ 25 (acoustic tumor center)
        coronal_y_norm_ = 0.50f; // y ~ 32
        sagittal_x_norm_ = 0.50f;
    } else if (active_profile_id_.find("fluorescence") != std::string::npos ||
               active_profile_id_.find("5ala") != std::string::npos ||
               active_profile_id_.find("robot") != std::string::npos) {
        twin = std::make_unique<SurgicalCore::HAL::FluorescenceRgbdSensorTwin>();
        color_mode_ = SurgicalCore::Renderer::PseudocolorMode::CONFOCAL_INVERTED;
        axial_z_norm_ = 0.32f;   // z ~ 20 (635 nm PpIX hotspot center)
        coronal_y_norm_ = 0.53f; // y ~ 34
        sagittal_x_norm_ = 0.47f;
    } else if (active_profile_id_.find("ivus") != std::string::npos ||
               active_profile_id_.find("pulsed_field") != std::string::npos ||
               active_profile_id_.find("ire") != std::string::npos) {
        twin = std::make_unique<SurgicalCore::HAL::IntraluminalIvusSensorTwin>();
        color_mode_ = SurgicalCore::Renderer::PseudocolorMode::OPTICAL_ATTENUATION;
        axial_z_norm_ = 0.50f;   // z ~ 32 (intraluminal eccentric plaque cross-section)
        coronal_y_norm_ = 0.50f; // y ~ 32
        sagittal_x_norm_ = 0.70f; // x ~ 45 (eccentric wall lesion r in [10..20], dx > 2)
    } else {
        twin = std::make_unique<SurgicalCore::HAL::OctVolumetricSensorTwin>();
        color_mode_ = SurgicalCore::Renderer::PseudocolorMode::DIGITAL_HE;
        axial_z_norm_ = 0.29f;   // z ~ 18 (OCT stratified tumor nodule center)
        coronal_y_norm_ = 0.50f; // y ~ 32
        sagittal_x_norm_ = 0.50f;
    }

    (void)twin->start();
    SurgicalCore::HAL::SensorFrameHeader hdr{};
    const bool ok = twin->poll_next_frame(hdr);
    if (ok && hdr.zero_copy_data_ptr != nullptr &&
        hdr.data_bytes >= raw_norm_voxels_.size() * sizeof(float)) {
        std::memcpy(raw_norm_voxels_.data(),
                    hdr.zero_copy_data_ptr,
                    raw_norm_voxels_.size() * sizeof(float));
    }
    twin->stop();

    for (uint32_t z = 0; z < kVolumeDim; ++z) {
        for (uint32_t y = 0; y < kVolumeDim; ++y) {
            for (uint32_t x = 0; x < kVolumeDim; ++x) {
                const float norm_v = raw_norm_voxels_[flatIndex(x, y, z)];
                volume_.set_voxel(x, y, z, mapNormalizedToReflectivityDb(norm_v));
            }
        }
    }

    rebuildMarginMeshLocked();
}

void MprSliceImageProvider::rebuildMarginMeshLocked() {
    margin_mesh_.clear();
    margin_mesh_.voxel_pitch_um = {kVoxelPitchUm, kVoxelPitchUm, kVoxelPitchUm};

    auto isTumor = [this](int x, int y, int z) noexcept -> bool {
        const float v = sampleNormalizedLocked(x, y, z);
        return v >= 0.72f && v < 0.93f;
    };

    // Subsample 3D tumor boundary & safety-floor proximity vertices (stride 2 for crisp real-time splatting)
    for (int z = 1; z < static_cast<int>(kVolumeDim) - 1; z += 2) {
        for (int y = 1; y < static_cast<int>(kVolumeDim) - 1; y += 2) {
            for (int x = 1; x < static_cast<int>(kVolumeDim) - 1; x += 2) {
                if (!isTumor(x, y, z)) {
                    continue;
                }
                const bool on_boundary =
                    !isTumor(x - 1, y, z) || !isTumor(x + 1, y, z) ||
                    !isTumor(x, y - 1, z) || !isTumor(x, y + 1, z) ||
                    !isTumor(x, y, z - 1) || !isTumor(x, y, z + 1);
                if (!on_boundary) {
                    continue;
                }

                bool near_floor = false;
                for (int dz = -4; dz <= 4 && !near_floor; dz += 2) {
                    for (int dy = -4; dy <= 4 && !near_floor; dy += 2) {
                        if (sampleNormalizedLocked(x, y + dy, z + dz) >= 0.93f) {
                            near_floor = true;
                        }
                    }
                }

                SurgicalCore::AI::MarginVertex mv{};
                mv.pos = {
                    (static_cast<float>(x) + 0.5f) * kVoxelPitchUm,
                    (static_cast<float>(y) + 0.5f) * kVoxelPitchUm,
                    (static_cast<float>(z) + 0.5f) * kVoxelPitchUm
                };
                mv.normal = {0.0f, 0.0f, -1.0f};
                mv.tumor_probability = near_floor ? 0.88f : 0.25f;
                mv.classification = near_floor
                    ? SurgicalCore::AI::TissueClass::INFILTRATIVE_PATHOLOGY
                    : SurgicalCore::AI::TissueClass::TARGET_PATHOLOGY;
                margin_mesh_.vertices.push_back(mv);
            }
        }
    }
}

float MprSliceImageProvider::sampleNormalizedLocked(int x, int y, int z) const noexcept {
    const int cx = std::clamp(x, 0, static_cast<int>(kVolumeDim) - 1);
    const int cy = std::clamp(y, 0, static_cast<int>(kVolumeDim) - 1);
    const int cz = std::clamp(z, 0, static_cast<int>(kVolumeDim) - 1);
    return raw_norm_voxels_[flatIndex(
        static_cast<uint32_t>(cx),
        static_cast<uint32_t>(cy),
        static_cast<uint32_t>(cz))];
}

QImage MprSliceImageProvider::requestImage(
    const QString& id,
    QSize* size,
    const QSize& requestedSize) {
    QString view_part = id;
    QUrlQuery query;
    const int q_idx = id.indexOf(QLatin1Char('?'));
    if (q_idx >= 0) {
        view_part = id.left(q_idx);
        query = QUrlQuery(id.mid(q_idx + 1));
    }
    const std::string view_raw = view_part.trimmed().toLower().toStdString();

    std::string view_key = "axial";
    if (view_raw == "projection" || view_raw == "mip" || view_raw == "3d") {
        view_key = "projection";
    } else if (view_raw == "coronal" || view_raw == "xz") {
        view_key = "coronal";
    } else if (view_raw == "sagittal" || view_raw == "yz") {
        view_key = "sagittal";
    } else {
        view_key = "axial";
    }

    const int default_dim = (view_key == "projection") ? 208 : 256;
    int out_w = default_dim;
    int out_h = default_dim;
    if (requestedSize.width() > 0 && requestedSize.height() > 0) {
        const int side = std::clamp(std::min(requestedSize.width(), requestedSize.height()), 96, 360);
        out_w = side;
        out_h = side;
    }
    if (size != nullptr) {
        *size = QSize(out_w, out_h);
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (query.hasQueryItem(QStringLiteral("profile"))) {
        const std::string req_prof = query.queryItemValue(QStringLiteral("profile")).toStdString();
        if (!req_prof.empty() && req_prof != active_profile_id_) {
            rebuildPhantomLocked(req_prof);
        }
    }

    float slice_z = axial_z_norm_;
    float slice_y = coronal_y_norm_;
    float slice_x = sagittal_x_norm_;
    float rx_deg = rot_x_deg_;
    float ry_deg = rot_y_deg_;
    bool alert_active = safety_floor_breached_;

    if (query.hasQueryItem(QStringLiteral("z"))) {
        slice_z = std::clamp(query.queryItemValue(QStringLiteral("z")).toFloat(), 0.08f, 0.92f);
    } else if (query.hasQueryItem(QStringLiteral("slice"))) {
        slice_z = std::clamp(query.queryItemValue(QStringLiteral("slice")).toFloat(), 0.08f, 0.92f);
    }
    if (query.hasQueryItem(QStringLiteral("y"))) {
        slice_y = std::clamp(query.queryItemValue(QStringLiteral("y")).toFloat(), 0.08f, 0.92f);
    }
    if (query.hasQueryItem(QStringLiteral("x"))) {
        slice_x = std::clamp(query.queryItemValue(QStringLiteral("x")).toFloat(), 0.08f, 0.92f);
    }
    if (query.hasQueryItem(QStringLiteral("rx"))) {
        rx_deg = std::clamp(query.queryItemValue(QStringLiteral("rx")).toFloat(), -85.0f, 85.0f);
    }
    if (query.hasQueryItem(QStringLiteral("ry"))) {
        ry_deg = query.queryItemValue(QStringLiteral("ry")).toFloat();
    }
    if (query.hasQueryItem(QStringLiteral("alert"))) {
        const QString a = query.queryItemValue(QStringLiteral("alert"));
        alert_active = alert_active || (a == QStringLiteral("1") || a.compare(QStringLiteral("true"), Qt::CaseInsensitive) == 0);
    }

    SurgicalCore::Renderer::CPURenderer renderer;
    renderer.bind_volume(volume_);
    renderer.bind_margin_mesh(margin_mesh_);

    SurgicalCore::Renderer::RenderConfig cfg{};
    cfg.width = static_cast<uint32_t>(out_w);
    cfg.height = static_cast<uint32_t>(out_h);
    cfg.color_mode = color_mode_;
    cfg.background_color = SurgicalCore::Renderer::ColorRGBA8{8, 15, 30, 255};

    SurgicalCore::Renderer::Camera3D cam{};
    SurgicalCore::Renderer::SlicePlane plane{};

    float active_slice_norm = slice_z;

    if (view_key == "projection") {
        cfg.ray_step_size_um = 10.0f;
        cfg.early_termination_alpha = 0.96f;
        cfg.enable_ai_margin_overlay = true;
        cfg.ai_margin_opacity = 0.75f;

        plane.enabled = false;
        plane.render_cross_section_only = false;

        const float rx_rad = rx_deg * (kPi / 180.0f);
        const float ry_rad = ry_deg * (kPi / 180.0f);
        const float orbit_r = 1650.0f;
        const float cos_x = std::cos(rx_rad);
        cam.target = {kCubeHalfUm, kCubeHalfUm, kCubeHalfUm};
        cam.eye = {
            kCubeHalfUm + orbit_r * cos_x * std::sin(ry_rad),
            kCubeHalfUm - orbit_r * std::sin(rx_rad),
            kCubeHalfUm - orbit_r * cos_x * std::cos(ry_rad)
        };
        cam.up = {0.0f, -1.0f, 0.0f};
        cam.fov_y_degrees = 42.0f;
    } else if (view_key == "coronal") {
        active_slice_norm = slice_y;
        const float y_um = slice_y * kCubeSpanUm;
        cfg.enable_ai_margin_overlay = false;
        plane.normal = {0.0f, 1.0f, 0.0f};
        plane.distance_um = y_um;
        plane.enabled = true;
        plane.render_cross_section_only = true;

        cam.target = {kCubeHalfUm, y_um, kCubeHalfUm};
        cam.eye = {kCubeHalfUm, y_um + kOrthoCamDistUm, kCubeHalfUm};
        cam.up = {0.0f, 0.0f, -1.0f};
        cam.fov_y_degrees = kOrthoFovDeg;
    } else if (view_key == "sagittal") {
        active_slice_norm = slice_x;
        const float x_um = slice_x * kCubeSpanUm;
        cfg.enable_ai_margin_overlay = false;
        plane.normal = {1.0f, 0.0f, 0.0f};
        plane.distance_um = x_um;
        plane.enabled = true;
        plane.render_cross_section_only = true;

        cam.target = {x_um, kCubeHalfUm, kCubeHalfUm};
        cam.eye = {x_um - kOrthoCamDistUm, kCubeHalfUm, kCubeHalfUm};
        cam.up = {0.0f, 0.0f, -1.0f};
        cam.fov_y_degrees = kOrthoFovDeg;
    } else {
        // Axial (XY En-Face cross-section at depth Z)
        active_slice_norm = slice_z;
        const float z_um = slice_z * kCubeSpanUm;
        cfg.enable_ai_margin_overlay = false;
        plane.normal = {0.0f, 0.0f, 1.0f};
        plane.distance_um = z_um;
        plane.enabled = true;
        plane.render_cross_section_only = true;

        cam.target = {kCubeHalfUm, kCubeHalfUm, z_um};
        cam.eye = {kCubeHalfUm, kCubeHalfUm, z_um - kOrthoCamDistUm};
        cam.up = {0.0f, -1.0f, 0.0f};
        cam.fov_y_degrees = kOrthoFovDeg;
    }

    renderer.set_config(cfg);
    renderer.set_camera(cam);
    renderer.set_slice_plane(plane);

    SurgicalCore::Renderer::Framebuffer fb(static_cast<uint32_t>(out_w), static_cast<uint32_t>(out_h));
    (void)renderer.render_frame(fb);

    QImage img(out_w, out_h, QImage::Format_RGBA8888);
    for (int y = 0; y < out_h; ++y) {
        uint8_t* dst_row = img.scanLine(y);
        const auto* src_row = fb.data() + static_cast<size_t>(y) * static_cast<size_t>(out_w);
        std::memcpy(dst_row, src_row, static_cast<size_t>(out_w) * sizeof(SurgicalCore::Renderer::ColorRGBA8));
    }

    if (view_key == "projection") {
        overlayProjectionHudLocked(img, rx_deg, ry_deg, alert_active);
    } else {
        overlayPlanarContoursLocked(img, view_key, active_slice_norm, alert_active);
    }

    rendered_frames_.fetch_add(1, std::memory_order_relaxed);
    return img;
}

void MprSliceImageProvider::overlayPlanarContoursLocked(
    QImage& img,
    const std::string& view_key,
    float slice_norm,
    bool alert_active) const {
    const int w = img.width();
    const int h = img.height();
    const int fixed_idx = std::clamp(
        static_cast<int>(slice_norm * static_cast<float>(kVolumeDim)),
        0,
        static_cast<int>(kVolumeDim) - 1);

    auto evalField = [&](int px, int py) noexcept -> float {
        const int u_vox = std::clamp((px * static_cast<int>(kVolumeDim)) / std::max(1, w),
                                     0,
                                     static_cast<int>(kVolumeDim) - 1);
        const int v_vox = std::clamp((py * static_cast<int>(kVolumeDim)) / std::max(1, h),
                                     0,
                                     static_cast<int>(kVolumeDim) - 1);
        if (view_key == "coronal") {
            return sampleNormalizedLocked(u_vox, fixed_idx, v_vox);
        }
        if (view_key == "sagittal") {
            return sampleNormalizedLocked(fixed_idx, u_vox, v_vox);
        }
        return sampleNormalizedLocked(u_vox, v_vox, fixed_idx);
    };

    const uint8_t tumor_r = alert_active ? 245U : 16U;
    const uint8_t tumor_g = alert_active ? 158U : 225U;
    const uint8_t tumor_b = alert_active ? 11U  : 145U;

    // 1. Pixel-accurate Tumor Margin Contour & d_SDF Safety-Floor Boundary Overlay
    for (int py = 1; py < h - 1; ++py) {
        uint8_t* row_ptr = img.scanLine(py);
        for (int px = 1; px < w - 1; ++px) {
            const float c = evalField(px, py);
            const bool c_tumor = (c >= 0.72f && c < 0.93f);
            const bool c_floor = (c >= 0.93f);

            const float n0 = evalField(px - 2 < 0 ? 0 : px - 2, py);
            const float n1 = evalField(px + 2 >= w ? w - 1 : px + 2, py);
            const float n2 = evalField(px, py - 2 < 0 ? 0 : py - 2);
            const float n3 = evalField(px, py + 2 >= h ? h - 1 : py + 2);

            if (c_floor) {
                const bool edge_floor = (n0 < 0.93f) || (n1 < 0.93f) || (n2 < 0.93f) || (n3 < 0.93f);
                if (edge_floor) {
                    // Vivid crimson-rose d_SDF = 0 inviolable floor contour
                    row_ptr[px * 4 + 0] = 244U;
                    row_ptr[px * 4 + 1] = 63U;
                    row_ptr[px * 4 + 2] = 94U;
                    row_ptr[px * 4 + 3] = 255U;
                } else if (((px + py) % 9) == 0) {
                    // Subtle safety-floor diagonal hazard hatch
                    row_ptr[px * 4 + 0] = static_cast<uint8_t>((row_ptr[px * 4 + 0] + 220U) / 2U);
                    row_ptr[px * 4 + 1] = static_cast<uint8_t>(row_ptr[px * 4 + 1] / 2U);
                    row_ptr[px * 4 + 2] = static_cast<uint8_t>((row_ptr[px * 4 + 2] + 80U) / 2U);
                }
            } else if (c_tumor) {
                auto isT = [](float v) noexcept { return v >= 0.72f && v < 0.93f; };
                const bool edge_tumor = !isT(n0) || !isT(n1) || !isT(n2) || !isT(n3);
                if (edge_tumor) {
                    row_ptr[px * 4 + 0] = tumor_r;
                    row_ptr[px * 4 + 1] = tumor_g;
                    row_ptr[px * 4 + 2] = tumor_b;
                    row_ptr[px * 4 + 3] = 255U;
                }
            } else {
                // Dashed d_SDF safety-cuff guardrail ~3 voxels above critical floor
                const int step = std::max(3, w / 22);
                const float f_near = std::max({
                    evalField(px, std::min(h - 1, py + step)),
                    evalField(px, std::max(0, py - step)),
                    evalField(std::min(w - 1, px + step), py),
                    evalField(std::max(0, px - step), py)
                });
                const float f_inner = std::max({
                    evalField(px, std::min(h - 1, py + step - 2)),
                    evalField(px, std::max(0, py - step + 2)),
                    evalField(std::min(w - 1, px + step - 2), py),
                    evalField(std::max(0, px - step + 2), py)
                });
                if (f_near >= 0.93f && f_inner < 0.93f && (((px + py) / 5) % 2 == 0)) {
                    row_ptr[px * 4 + 0] = 56U;
                    row_ptr[px * 4 + 1] = 189U;
                    row_ptr[px * 4 + 2] = 248U;
                    row_ptr[px * 4 + 3] = 255U;
                }
            }
        }
    }

    // 2. Synchronized MPR Crosshair & Legend HUD via QPainter
    QPainter painter(&img);
    painter.setRenderHint(QPainter::Antialiasing, true);

    int cross_x = w / 2;
    int cross_y = h / 2;
    if (view_key == "axial") {
        cross_x = static_cast<int>(sagittal_x_norm_ * static_cast<float>(w));
        cross_y = static_cast<int>(coronal_y_norm_ * static_cast<float>(h));
    } else if (view_key == "coronal") {
        cross_x = static_cast<int>(sagittal_x_norm_ * static_cast<float>(w));
        cross_y = static_cast<int>(axial_z_norm_ * static_cast<float>(h));
    } else if (view_key == "sagittal") {
        cross_x = static_cast<int>(coronal_y_norm_ * static_cast<float>(w));
        cross_y = static_cast<int>(axial_z_norm_ * static_cast<float>(h));
    }

    QPen cross_pen(QColor(56, 189, 248, 105));
    cross_pen.setWidth(1);
    cross_pen.setStyle(Qt::DashLine);
    painter.setPen(cross_pen);
    painter.drawLine(0, cross_y, std::max(0, cross_x - 8), cross_y);
    painter.drawLine(std::min(w, cross_x + 8), cross_y, w, cross_y);
    painter.drawLine(cross_x, 0, cross_x, std::max(0, cross_y - 8));
    painter.drawLine(cross_x, std::min(h, cross_y + 8), cross_x, h);
}

void MprSliceImageProvider::overlayProjectionHudLocked(
    QImage& img,
    float rot_x_deg,
    float rot_y_deg,
    bool alert_active) const {
    QPainter painter(&img);
    painter.setRenderHint(QPainter::Antialiasing, true);

    const float w = static_cast<float>(img.width());
    const float h = static_cast<float>(img.height());
    const float cx = w * 0.5f;
    const float cy = h * 0.5f;
    const float scale = std::min(w, h) * 0.34f;

    const float rx = rot_x_deg * (kPi / 180.0f);
    const float ry = rot_y_deg * (kPi / 180.0f);

    auto projectUnit = [&](float ux, float uy, float uz) -> QPointF {
        // ux, uy, uz in [-1, 1] around volume center
        const float x1 = ux * std::cos(ry) - uz * std::sin(ry);
        const float z1 = ux * std::sin(ry) + uz * std::cos(ry);
        const float y2 = uy * std::cos(rx) - z1 * std::sin(rx);
        return QPointF(cx + x1 * scale, cy + y2 * scale);
    };

    // Draw 3D Volume Bounding Cube Wireframe
    QPen box_pen(QColor(56, 189, 248, 70));
    box_pen.setWidth(1);
    painter.setPen(box_pen);
    const QPointF corners[8] = {
        projectUnit(-1.0f, -1.0f, -1.0f),
        projectUnit( 1.0f, -1.0f, -1.0f),
        projectUnit( 1.0f,  1.0f, -1.0f),
        projectUnit(-1.0f,  1.0f, -1.0f),
        projectUnit(-1.0f, -1.0f,  1.0f),
        projectUnit( 1.0f, -1.0f,  1.0f),
        projectUnit( 1.0f,  1.0f,  1.0f),
        projectUnit(-1.0f,  1.0f,  1.0f)
    };
    const int edges[12][2] = {
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}
    };
    for (const auto& e : edges) {
        painter.drawLine(corners[e[0]], corners[e[1]]);
    }

    // Draw 3D Tumor Margin Iso-Contour Ellipsoid Rings around active target center
    QPen margin_pen(alert_active ? QColor(245, 158, 11, 235) : QColor(16, 225, 145, 235));
    margin_pen.setWidth(2);
    painter.setPen(margin_pen);
    constexpr int kSegments = 32;
    QPointF prev_eq;
    QPointF prev_mer;
    for (int i = 0; i <= kSegments; ++i) {
        const float theta = (2.0f * kPi * static_cast<float>(i)) / static_cast<float>(kSegments);
        const QPointF pt_eq = projectUnit(0.42f * std::cos(theta), -0.18f, 0.42f * std::sin(theta));
        const QPointF pt_mer = projectUnit(0.42f * std::cos(theta), -0.18f + 0.28f * std::sin(theta), 0.0f);
        if (i > 0) {
            painter.drawLine(prev_eq, pt_eq);
            painter.drawLine(prev_mer, pt_mer);
        }
        prev_eq = pt_eq;
        prev_mer = pt_mer;
    }

    // Draw 3D d_SDF Safety-Floor Plane Wireframe (at deep Z = +0.50)
    QPen floor_pen(alert_active ? QColor(239, 68, 68, 235) : QColor(244, 63, 94, 230));
    floor_pen.setWidth(2);
    floor_pen.setStyle(Qt::DashLine);
    painter.setPen(floor_pen);
    const QPointF f0 = projectUnit(-1.0f, 0.50f, -1.0f);
    const QPointF f1 = projectUnit( 1.0f, 0.50f, -1.0f);
    const QPointF f2 = projectUnit( 1.0f, 0.50f,  1.0f);
    const QPointF f3 = projectUnit(-1.0f, 0.50f,  1.0f);
    painter.drawLine(f0, f1);
    painter.drawLine(f1, f2);
    painter.drawLine(f2, f3);
    painter.drawLine(f3, f0);
}

} // namespace SurgicalCore::Cockpit
