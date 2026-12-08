#pragma once

#include <QImage>
#include <QQuickImageProvider>
#include <QSize>
#include <QString>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "cpu_renderer.hpp"
#include "segmentation_types.hpp"
#include "svo_volume.hpp"

namespace SurgicalCore::Cockpit {

/**
 * @brief Live 3D Multi-Planar Reconstruction (MPR) Qt Quick Image Provider (`image://mpr/<view>`).
 *
 * Backed by `SurgicalCore::Renderer::CPURenderer` operating over an active `64x64x64`
 * multi-modal phantom volume (`oct_laser_microablation`, `ultrasound_hifu_ablation`,
 * `fluorescence_robot_resection`, or `ivus_ecg_pulsed_field`), rendering:
 *  - `axial`      : XY En-Face cross-section with tumor margin & d_SDF safety-floor contours
 *  - `coronal`    : XZ Deep-Bed cross-section with tumor margin & d_SDF safety-floor contours
 *  - `sagittal`   : YZ Lateral cross-section with tumor margin & d_SDF safety-floor contours
 *  - `projection` : 3D Raymarched Depth-MIP / Iso-Surface projection with 3D AI MarginMesh & d_SDF floor
 */
class MprSliceImageProvider final : public QQuickImageProvider {
public:
    static constexpr uint32_t kVolumeDim = 64;
    static constexpr float    kVoxelPitchUm = 15.625f; // 64 * 15.625 = 1000.0 um isotropic render cube

    explicit MprSliceImageProvider(const std::string& initial_profile = "oct_laser_microablation");
    ~MprSliceImageProvider() override = default;

    void setActiveProfile(const std::string& profile_id);
    [[nodiscard]] std::string activeProfile() const;

    void setSlicePositions(float axial_z_norm, float coronal_y_norm, float sagittal_x_norm);
    void setProjectionAngles(float rot_x_deg, float rot_y_deg);
    void setSafetyFloorBreached(bool breached);

    [[nodiscard]] uint64_t renderedFrameCount() const noexcept {
        return rendered_frames_.load(std::memory_order_relaxed);
    }

    QImage requestImage(const QString& id, QSize* size, const QSize& requestedSize) override;

private:
    void rebuildPhantomLocked(const std::string& profile_id);
    void rebuildMarginMeshLocked();

    [[nodiscard]] float sampleNormalizedLocked(int x, int y, int z) const noexcept;

    void overlayPlanarContoursLocked(
        QImage& img,
        const std::string& view_key,
        float slice_norm,
        bool alert_active) const;

    void overlayProjectionHudLocked(
        QImage& img,
        float rot_x_deg,
        float rot_y_deg,
        bool alert_active) const;

    mutable std::mutex mutex_;
    std::string active_profile_id_;
    SurgicalCore::Reconstruction::SVOVolume volume_;
    std::vector<float> raw_norm_voxels_;
    SurgicalCore::AI::MarginMesh margin_mesh_;
    SurgicalCore::Renderer::PseudocolorMode color_mode_{
        SurgicalCore::Renderer::PseudocolorMode::DIGITAL_HE
    };

    float axial_z_norm_{0.35f};
    float coronal_y_norm_{0.50f};
    float sagittal_x_norm_{0.55f};
    float rot_x_deg_{25.0f};
    float rot_y_deg_{-35.0f};
    bool  safety_floor_breached_{false};

    std::atomic<uint64_t> rendered_frames_{0};
};

} // namespace SurgicalCore::Cockpit
