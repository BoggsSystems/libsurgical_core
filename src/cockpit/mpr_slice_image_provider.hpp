#pragma once

#include <QImage>
#include <QQuickImageProvider>
#include <QSize>
#include <QString>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "cpu_renderer.hpp"
#include "margin_clearance_calculator.hpp"
#include "multimodal_sensor_twins.hpp"
#include "onnx_inference_engine.hpp"
#include "segmentation_types.hpp"
#include "svo_volume.hpp"
#include "vulkan_renderer.hpp"

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
#include "metal/metal_gpu_raymarcher.hpp"
#endif

namespace SurgicalCore::Cockpit {

/**
 * @brief Live Streaming 3D Multi-Planar Reconstruction (MPR) Qt Quick Image Provider (`image://mpr/<view>`).
 *
 * Backed by `SurgicalCore::Renderer::CPURenderer` operating over a live streaming `64x64x64`
 * multi-modal volume (`oct_laser_microablation`, `ultrasound_hifu_ablation`,
 * `fluorescence_robot_resection`, `ivus_ecg_pulsed_field`, or an imported DICOM Part 10 3D volume),
 * with optional real-time `ONNXInferenceEngine` 3D tumor probability & `d_SDF` iso-contour overlay.
 */
class MprSliceImageProvider final : public QQuickImageProvider {
public:
    static constexpr uint32_t kVolumeDim = 64;
    static constexpr float    kVoxelPitchUm = 15.625f; // 64 * 15.625 = 1000.0 um isotropic render cube

    explicit MprSliceImageProvider(const std::string& initial_profile = "oct_laser_microablation");
    ~MprSliceImageProvider() override;

    void setActiveProfile(const std::string& profile_id);
    [[nodiscard]] std::string activeProfile() const;

    void setSlicePositions(float axial_z_norm, float coronal_y_norm, float sagittal_x_norm);
    void setProjectionAngles(float rot_x_deg, float rot_y_deg);
    void setSafetyFloorBreached(bool breached);

    void setSafetyFloorUm(float safety_floor_um);
    [[nodiscard]] float safetyFloorUm() const noexcept;

    void setSdfWarnBandUm(float warn_band_um);
    [[nodiscard]] float sdfWarnBandUm() const noexcept;

    void setArmedState(bool armed);
    [[nodiscard]] bool isArmedState() const noexcept;

    [[nodiscard]] std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> vulkan_renderer() const noexcept {
        return vulkan_renderer_;
    }

    void setDefaultViewportResolution(uint32_t width, uint32_t height);

    [[nodiscard]] double last_gpu_frame_ms() const noexcept {
        return last_gpu_frame_ms_.load(std::memory_order_acquire);
    }
    [[nodiscard]] double lastGpuFrameMs() const noexcept { return last_gpu_frame_ms(); }
    [[nodiscard]] std::string gpu_device_name() const;
    [[nodiscard]] std::string gpuDeviceName() const { return gpu_device_name(); }
    [[nodiscard]] bool is_hardware_gpu_active() const noexcept;
    [[nodiscard]] uint32_t active_modality_palette() const noexcept;

    /// Polls the next live volumetric sensor tick and dynamically updates all 3D MPR slices & contours.
    bool advance_live_stream_frame();
    bool advanceLiveStreamFrame() { return advance_live_stream_frame(); }

    [[nodiscard]] uint64_t live_stream_frame_index() const noexcept {
        return stream_frame_index_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint64_t liveStreamFrameIndex() const noexcept { return live_stream_frame_index(); }

    /// Enables/disables real `ONNXInferenceEngine` (`micro_unet3d_64.onnx`) 3D tumor probability & SDF iso-contours.
    bool set_onnx_inference_overlay_enabled(bool enabled, const std::string& onnx_model_path = {});
    [[nodiscard]] bool is_onnx_inference_overlay_enabled() const noexcept {
        return onnx_overlay_enabled_.load(std::memory_order_acquire);
    }
    [[nodiscard]] float last_onnx_min_sdf_um() const noexcept;
    [[nodiscard]] double last_onnx_inference_ms() const noexcept;

    /// Imports a standard DICOM Part 10 Explicit VR Little Endian 3D volume directly into the MPR engine.
    bool load_dicom_part10_volume(const std::string& filepath);
    [[nodiscard]] std::string loaded_dicom_patient_id() const;

    [[nodiscard]] uint64_t renderedFrameCount() const noexcept {
        return rendered_frames_.load(std::memory_order_relaxed);
    }

    QImage requestImage(const QString& id, QSize* size, const QSize& requestedSize) override;

private:
    void rebuildPhantomLocked(const std::string& profile_id);
    void syncVolumeFromNormalizedLocked();
    void refreshInferenceAndMeshLocked();
    void rebuildMarginMeshLocked();
    void rebuildSdfFieldLocked();
    void syncVulkanRendererLocked();
    bool runOnnxSegmentationLocked();

    [[nodiscard]] float sampleNormalizedLocked(int x, int y, int z) const noexcept;
    [[nodiscard]] float sampleTumorProbabilityLocked(int x, int y, int z) const noexcept;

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
    std::string loaded_dicom_patient_id_;
    bool using_imported_dicom_{false};

    std::unique_ptr<SurgicalCore::HAL::VirtualSensorTwinBase> active_twin_;
    SurgicalCore::Reconstruction::SVOVolume volume_;
    std::vector<float> base_norm_voxels_;
    std::vector<float> raw_norm_voxels_;
    std::vector<float> db_xyz_voxels_;
    std::vector<float> sdf_um_xyz_;
    uint64_t gpu_volume_generation_{1};
    uint64_t gpu_sdf_generation_{1};
    SurgicalCore::AI::MarginMesh margin_mesh_;

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    std::unique_ptr<SurgicalCore::Renderer::Metal::MetalGpuRaymarcher> metal_gpu_;
#endif
    std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> vulkan_renderer_;

    std::unique_ptr<SurgicalCore::AI::ONNXInferenceEngine> onnx_engine_;
    std::unique_ptr<SurgicalCore::AI::MarginClearanceCalculator> clearance_calc_;
    SurgicalCore::AI::VoxelProbabilityMap onnx_prob_map_;
    std::vector<float> onnx_xyz_probs_;
    bool onnx_probs_valid_{false};
    float last_onnx_min_sdf_um_{0.0f};
    double last_onnx_inference_ms_{0.0};

    SurgicalCore::Renderer::PseudocolorMode color_mode_{
        SurgicalCore::Renderer::PseudocolorMode::DIGITAL_HE
    };
    uint32_t modality_palette_{0};
    float    safety_floor_um_{350.0f};
    float    sdf_warn_band_um_{300.0f};
    float    computed_min_sdf_um_{950.0f};
    bool     armed_state_{false};
    uint32_t default_width_{1280};
    uint32_t default_height_{720};

    float axial_z_norm_{0.35f};
    float coronal_y_norm_{0.50f};
    float sagittal_x_norm_{0.55f};
    float rot_x_deg_{25.0f};
    float rot_y_deg_{-35.0f};
    bool  safety_floor_breached_{false};

    std::atomic<bool> onnx_overlay_enabled_{false};
    std::atomic<uint64_t> stream_frame_index_{0};
    std::atomic<uint64_t> rendered_frames_{0};
    std::atomic<double> last_gpu_frame_ms_{0.0};
};

} // namespace SurgicalCore::Cockpit
