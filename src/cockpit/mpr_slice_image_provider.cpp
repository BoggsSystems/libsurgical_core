#include "mpr_slice_image_provider.hpp"

#include <QColor>
#include <QPainter>
#include <QPen>
#include <QUrlQuery>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>

#include "model_config.hpp"
#include "surgical_clinical.hpp"

namespace SurgicalCore::Cockpit {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kCubeSpanUm = MprSliceImageProvider::kVolumeDim * MprSliceImageProvider::kVoxelPitchUm; // 1000.0f
constexpr float kCubeHalfUm = kCubeSpanUm * 0.5f;                                                       // 500.0f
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

constexpr float kEdtInfSq = 1e12f;
constexpr float kClinicalSdfScaleUmPerVoxel = 105.0f;

void edt1dSquared(const float* f, float* d, int n, int* v, float* z) noexcept {
    int k = 0;
    v[0] = 0;
    z[0] = -1e20f;
    z[1] = +1e20f;
    for (int q = 1; q < n; ++q) {
        float s = 0.0f;
        while (true) {
            const int vk = v[k];
            s = ((f[q] + static_cast<float>(q * q)) - (f[vk] + static_cast<float>(vk * vk))) /
                static_cast<float>(2 * q - 2 * vk);
            if (s > z[k]) {
                break;
            }
            --k;
            if (k < 0) {
                k = 0;
                break;
            }
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = +1e20f;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < static_cast<float>(q)) {
            ++k;
        }
        const int dx = q - v[k];
        d[q] = static_cast<float>(dx * dx) + f[v[k]];
    }
}

void compute3dSquaredEdt(std::vector<float>& grid, uint32_t dim) {
    const int n = static_cast<int>(dim);
    std::vector<float> f(static_cast<size_t>(n));
    std::vector<float> d(static_cast<size_t>(n));
    std::vector<int>   v(static_cast<size_t>(n) + 1U);
    std::vector<float> z(static_cast<size_t>(n) + 2U);

    // Pass 1: X
    for (int iz = 0; iz < n; ++iz) {
        for (int iy = 0; iy < n; ++iy) {
            const size_t row = (static_cast<size_t>(iz) * static_cast<size_t>(n) + static_cast<size_t>(iy)) *
                               static_cast<size_t>(n);
            for (int ix = 0; ix < n; ++ix) {
                f[static_cast<size_t>(ix)] = grid[row + static_cast<size_t>(ix)];
            }
            edt1dSquared(f.data(), d.data(), n, v.data(), z.data());
            for (int ix = 0; ix < n; ++ix) {
                grid[row + static_cast<size_t>(ix)] = d[static_cast<size_t>(ix)];
            }
        }
    }

    // Pass 2: Y
    for (int iz = 0; iz < n; ++iz) {
        for (int ix = 0; ix < n; ++ix) {
            for (int iy = 0; iy < n; ++iy) {
                f[static_cast<size_t>(iy)] =
                    grid[(static_cast<size_t>(iz) * static_cast<size_t>(n) + static_cast<size_t>(iy)) *
                             static_cast<size_t>(n) +
                         static_cast<size_t>(ix)];
            }
            edt1dSquared(f.data(), d.data(), n, v.data(), z.data());
            for (int iy = 0; iy < n; ++iy) {
                grid[(static_cast<size_t>(iz) * static_cast<size_t>(n) + static_cast<size_t>(iy)) *
                         static_cast<size_t>(n) +
                     static_cast<size_t>(ix)] = d[static_cast<size_t>(iy)];
            }
        }
    }

    // Pass 3: Z
    for (int iy = 0; iy < n; ++iy) {
        for (int ix = 0; ix < n; ++ix) {
            for (int iz = 0; iz < n; ++iz) {
                f[static_cast<size_t>(iz)] =
                    grid[(static_cast<size_t>(iz) * static_cast<size_t>(n) + static_cast<size_t>(iy)) *
                             static_cast<size_t>(n) +
                         static_cast<size_t>(ix)];
            }
            edt1dSquared(f.data(), d.data(), n, v.data(), z.data());
            for (int iz = 0; iz < n; ++iz) {
                grid[(static_cast<size_t>(iz) * static_cast<size_t>(n) + static_cast<size_t>(iy)) *
                         static_cast<size_t>(n) +
                     static_cast<size_t>(ix)] = d[static_cast<size_t>(iz)];
            }
        }
    }
}

} // namespace

MprSliceImageProvider::MprSliceImageProvider(const std::string& initial_profile)
    : QQuickImageProvider(QQuickImageProvider::Image),
      volume_(kVolumeDim,
              kVolumeDim,
              kVolumeDim,
              SurgicalCore::Reconstruction::Vec3f{kVoxelPitchUm, kVoxelPitchUm, kVoxelPitchUm}),
      base_norm_voxels_(static_cast<size_t>(kVolumeDim) * kVolumeDim * kVolumeDim, 0.0f),
      raw_norm_voxels_(static_cast<size_t>(kVolumeDim) * kVolumeDim * kVolumeDim, 0.0f),
      db_xyz_voxels_(static_cast<size_t>(kVolumeDim) * kVolumeDim * kVolumeDim, 14.0f),
      sdf_um_xyz_(static_cast<size_t>(kVolumeDim) * kVolumeDim * kVolumeDim, 1000.0f),
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
      metal_gpu_(std::make_unique<SurgicalCore::Renderer::Metal::MetalGpuRaymarcher>()),
#endif
      vulkan_renderer_(std::make_shared<SurgicalCore::Renderer::VulkanRenderer>()),
      clearance_calc_(std::make_unique<SurgicalCore::AI::MarginClearanceCalculator>()),
      onnx_xyz_probs_(static_cast<size_t>(kVolumeDim) * kVolumeDim * kVolumeDim, 0.0f) {
    std::lock_guard<std::mutex> lock(mutex_);
    rebuildPhantomLocked(initial_profile);
}

MprSliceImageProvider::~MprSliceImageProvider() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_twin_) {
        active_twin_->stop();
        active_twin_.reset();
    }
}

void MprSliceImageProvider::setActiveProfile(const std::string& profile_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!using_imported_dicom_ && profile_id == active_profile_id_) {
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
    syncVulkanRendererLocked();
}

void MprSliceImageProvider::setSafetyFloorUm(float safety_floor_um) {
    std::lock_guard<std::mutex> lock(mutex_);
    safety_floor_um_ = std::clamp(safety_floor_um, 50.0f, 3200.0f);
    sdf_warn_band_um_ = std::clamp(safety_floor_um_ * 0.5f, 150.0f, 600.0f);
    syncVulkanRendererLocked();
}

float MprSliceImageProvider::safetyFloorUm() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return safety_floor_um_;
}

void MprSliceImageProvider::setSdfWarnBandUm(float warn_band_um) {
    std::lock_guard<std::mutex> lock(mutex_);
    sdf_warn_band_um_ = std::clamp(warn_band_um, 50.0f, 1500.0f);
    syncVulkanRendererLocked();
}

float MprSliceImageProvider::sdfWarnBandUm() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return sdf_warn_band_um_;
}

void MprSliceImageProvider::setArmedState(bool armed) {
    std::lock_guard<std::mutex> lock(mutex_);
    armed_state_ = armed;
    syncVulkanRendererLocked();
}

bool MprSliceImageProvider::isArmedState() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return armed_state_;
}

void MprSliceImageProvider::setDefaultViewportResolution(uint32_t width, uint32_t height) {
    std::lock_guard<std::mutex> lock(mutex_);
    default_width_  = std::clamp<uint32_t>(width, 64U, 3840U);
    default_height_ = std::clamp<uint32_t>(height, 64U, 2160U);
}

std::string MprSliceImageProvider::gpu_device_name() const {
    if (vulkan_renderer_ && vulkan_renderer_->is_native_vulkan_linked() &&
        vulkan_renderer_->is_hardware_gpu()) {
        return vulkan_renderer_->get_device_info().device_name;
    }
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    if (metal_gpu_ && metal_gpu_->is_available()) {
        return metal_gpu_->formatted_backend_label();
    }
#endif
    return "Portable CPU Fallback";
}

bool MprSliceImageProvider::is_hardware_gpu_active() const noexcept {
    if (vulkan_renderer_ && vulkan_renderer_->is_hardware_gpu()) {
        return true;
    }
#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    return metal_gpu_ && metal_gpu_->is_available();
#else
    return false;
#endif
}

uint32_t MprSliceImageProvider::active_modality_palette() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return modality_palette_;
}

bool MprSliceImageProvider::set_onnx_inference_overlay_enabled(
    bool enabled,
    const std::string& onnx_model_path) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled) {
        onnx_overlay_enabled_.store(false, std::memory_order_release);
        onnx_probs_valid_ = false;
        rebuildMarginMeshLocked();
        rebuildSdfFieldLocked();
        return true;
    }

    SurgicalCore::AI::ModelConfig cfg{};
    if (!onnx_model_path.empty()) {
        cfg.model_file_path = onnx_model_path;
    } else {
#ifdef SURGICAL_CORE_ROOT_DIR_STR
        cfg.model_file_path = std::string(SURGICAL_CORE_ROOT_DIR_STR) + "/models/micro_unet3d_64.onnx";
#else
        cfg.model_file_path = "models/micro_unet3d_64.onnx";
#endif
    }
    cfg.probability_threshold = 0.50f;
    cfg.allow_heuristic_fallback = true;

    if (!onnx_engine_) {
        onnx_engine_ = std::make_unique<SurgicalCore::AI::ONNXInferenceEngine>(cfg);
    }
    (void)onnx_engine_->configure(cfg);

    onnx_overlay_enabled_.store(true, std::memory_order_release);
    const bool ok = runOnnxSegmentationLocked();
    if (!ok) {
        rebuildMarginMeshLocked();
    }
    rebuildSdfFieldLocked();
    return ok;
}

float MprSliceImageProvider::last_onnx_min_sdf_um() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_onnx_min_sdf_um_;
}

double MprSliceImageProvider::last_onnx_inference_ms() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_onnx_inference_ms_;
}

std::string MprSliceImageProvider::loaded_dicom_patient_id() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return loaded_dicom_patient_id_;
}

bool MprSliceImageProvider::advance_live_stream_frame() {
    std::lock_guard<std::mutex> lock(mutex_);

    const uint64_t next_tick = stream_frame_index_.fetch_add(1, std::memory_order_acq_rel) + 1ULL;

    if (!using_imported_dicom_ && active_twin_ && active_twin_->is_running()) {
        SurgicalCore::HAL::SensorFrameHeader hdr{};
        if (active_twin_->poll_next_frame(hdr) && hdr.zero_copy_data_ptr != nullptr &&
            hdr.data_bytes >= base_norm_voxels_.size() * sizeof(float)) {
            std::memcpy(
                base_norm_voxels_.data(),
                hdr.zero_copy_data_ptr,
                base_norm_voxels_.size() * sizeof(float));
        }
    }

    // Apply physiological respiratory / cardiac micro-kinematics & coherent backscatter shimmer
    // across the full 64^3 volume so axial, coronal, sagittal & 3D slices evolve dynamically per tick.
    const float phase = static_cast<float>(next_tick) * 0.42f;
    const float shift_x = 1.15f * std::sin(phase);
    const float shift_y = 0.90f * std::cos(phase * 0.85f);
    const float shift_z = 0.65f * std::sin(phase * 0.60f);

    auto sampleBaseClamped = [this](int x, int y, int z) noexcept -> float {
        const int cx = std::clamp(x, 0, static_cast<int>(kVolumeDim) - 1);
        const int cy = std::clamp(y, 0, static_cast<int>(kVolumeDim) - 1);
        const int cz = std::clamp(z, 0, static_cast<int>(kVolumeDim) - 1);
        return base_norm_voxels_[flatIndex(
            static_cast<uint32_t>(cx),
            static_cast<uint32_t>(cy),
            static_cast<uint32_t>(cz))];
    };

    for (uint32_t z = 0; z < kVolumeDim; ++z) {
        for (uint32_t y = 0; y < kVolumeDim; ++y) {
            for (uint32_t x = 0; x < kVolumeDim; ++x) {
                const float sx = static_cast<float>(x) - shift_x;
                const float sy = static_cast<float>(y) - shift_y;
                const float sz = static_cast<float>(z) - shift_z;

                const int x0 = static_cast<int>(std::floor(sx));
                const int y0 = static_cast<int>(std::floor(sy));
                const int z0 = static_cast<int>(std::floor(sz));
                const float fx = sx - static_cast<float>(x0);
                const float fy = sy - static_cast<float>(y0);
                const float fz = sz - static_cast<float>(z0);

                // Preserve inviolable deep OAR safety floor sharp threshold (>= 0.93)
                const float raw_here = sampleBaseClamped(
                    static_cast<int>(x), static_cast<int>(y), static_cast<int>(z));
                if (raw_here >= 0.93f) {
                    raw_norm_voxels_[flatIndex(x, y, z)] = raw_here;
                    continue;
                }

                const float c000 = sampleBaseClamped(x0, y0, z0);
                const float c100 = sampleBaseClamped(x0 + 1, y0, z0);
                const float c010 = sampleBaseClamped(x0, y0 + 1, z0);
                const float c110 = sampleBaseClamped(x0 + 1, y0 + 1, z0);
                const float c001 = sampleBaseClamped(x0, y0, z0 + 1);
                const float c101 = sampleBaseClamped(x0 + 1, y0, z0 + 1);
                const float c011 = sampleBaseClamped(x0, y0 + 1, z0 + 1);
                const float c111 = sampleBaseClamped(x0 + 1, y0 + 1, z0 + 1);

                const float c00 = c000 * (1.0f - fx) + c100 * fx;
                const float c10 = c010 * (1.0f - fx) + c110 * fx;
                const float c01 = c001 * (1.0f - fx) + c101 * fx;
                const float c11 = c011 * (1.0f - fx) + c111 * fx;
                const float c0 = c00 * (1.0f - fy) + c10 * fy;
                const float c1 = c01 * (1.0f - fy) + c11 * fy;
                float interp = c0 * (1.0f - fz) + c1 * fz;

                if (interp > 0.08f && interp < 0.92f) {
                    const float ripple = 0.032f * std::sin(
                        phase + static_cast<float>(x) * 0.21f +
                        static_cast<float>(y) * 0.17f +
                        static_cast<float>(z) * 0.25f);
                    interp = std::clamp(interp + ripple, 0.09f, 0.91f);
                }

                raw_norm_voxels_[flatIndex(x, y, z)] = std::clamp(interp, 0.0f, 1.0f);
            }
        }
    }

    syncVolumeFromNormalizedLocked();
    refreshInferenceAndMeshLocked();
    return true;
}

bool MprSliceImageProvider::load_dicom_part10_volume(const std::string& filepath) {
    SurgicalCore::Clinical::DicomPart10VolumeData dcm{};
    if (!SurgicalCore::Clinical::DicomPart10IO::read_file(filepath, dcm)) {
        return false;
    }
    if (dcm.dim_x == 0 || dcm.dim_y == 0 || dcm.dim_z == 0 || dcm.voxels.empty()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (active_twin_) {
        active_twin_->stop();
        active_twin_.reset();
    }

    using_imported_dicom_ = true;
    loaded_dicom_patient_id_ = dcm.patient_id;
    active_profile_id_ = "dicom_part10:" + (dcm.patient_id.empty() ? "IMPORTED" : dcm.patient_id);
    stream_frame_index_.store(0, std::memory_order_release);

    const uint32_t sx_dim = dcm.dim_x;
    const uint32_t sy_dim = dcm.dim_y;
    const uint32_t sz_dim = dcm.dim_z;
    const bool is_u16 = (dcm.bits_allocated == 16U);

    auto sampleDicomNorm = [&](uint32_t sx, uint32_t sy, uint32_t sz) -> float {
        const size_t vox_idx =
            (static_cast<size_t>(sz) * static_cast<size_t>(sy_dim) + static_cast<size_t>(sy)) *
                static_cast<size_t>(sx_dim) +
            static_cast<size_t>(sx);
        if (is_u16) {
            const size_t byte_off = vox_idx * 2U;
            if (byte_off + 1U >= dcm.voxels.size()) {
                return 0.0f;
            }
            const uint16_t val = static_cast<uint16_t>(dcm.voxels[byte_off]) |
                                 (static_cast<uint16_t>(dcm.voxels[byte_off + 1U]) << 8U);
            return static_cast<float>(val) / 65535.0f;
        }
        if (vox_idx >= dcm.voxels.size()) {
            return 0.0f;
        }
        return static_cast<float>(dcm.voxels[vox_idx]) / 255.0f;
    };

    for (uint32_t z = 0; z < kVolumeDim; ++z) {
        const uint32_t src_z = std::min(sz_dim - 1U, (z * sz_dim) / kVolumeDim);
        for (uint32_t y = 0; y < kVolumeDim; ++y) {
            const uint32_t src_y = std::min(sy_dim - 1U, (y * sy_dim) / kVolumeDim);
            for (uint32_t x = 0; x < kVolumeDim; ++x) {
                const uint32_t src_x = std::min(sx_dim - 1U, (x * sx_dim) / kVolumeDim);
                const float norm_val = sampleDicomNorm(src_x, src_y, src_z);
                base_norm_voxels_[flatIndex(x, y, z)] = norm_val;
                raw_norm_voxels_[flatIndex(x, y, z)] = norm_val;
            }
        }
    }

    syncVolumeFromNormalizedLocked();
    refreshInferenceAndMeshLocked();
    return true;
}

void MprSliceImageProvider::rebuildPhantomLocked(const std::string& profile_id) {
    using_imported_dicom_ = false;
    loaded_dicom_patient_id_.clear();
    stream_frame_index_.store(0, std::memory_order_release);

    if (active_twin_) {
        active_twin_->stop();
        active_twin_.reset();
    }

    active_profile_id_ = profile_id.empty() ? "oct_laser_microablation" : profile_id;

    if (active_profile_id_.find("ultrasound") != std::string::npos ||
        active_profile_id_.find("hifu") != std::string::npos) {
        active_twin_ = std::make_unique<SurgicalCore::HAL::Ultrasound3DSensorTwin>();
        color_mode_ = SurgicalCore::Renderer::PseudocolorMode::OCT_GRAYSCALE;
        modality_palette_ = 1U;
        safety_floor_um_ = 500.0f;
        axial_z_norm_ = 0.39f;   // z ~ 25 (acoustic tumor center)
        coronal_y_norm_ = 0.50f; // y ~ 32
        sagittal_x_norm_ = 0.50f;
    } else if (active_profile_id_.find("fluorescence") != std::string::npos ||
               active_profile_id_.find("5ala") != std::string::npos ||
               active_profile_id_.find("robot") != std::string::npos) {
        active_twin_ = std::make_unique<SurgicalCore::HAL::FluorescenceRgbdSensorTwin>();
        color_mode_ = SurgicalCore::Renderer::PseudocolorMode::CONFOCAL_INVERTED;
        modality_palette_ = 2U;
        safety_floor_um_ = 450.0f;
        axial_z_norm_ = 0.32f;   // z ~ 20 (635 nm PpIX hotspot center)
        coronal_y_norm_ = 0.53f; // y ~ 34
        sagittal_x_norm_ = 0.47f;
    } else if (active_profile_id_.find("ivus") != std::string::npos ||
               active_profile_id_.find("pulsed_field") != std::string::npos ||
               active_profile_id_.find("ire") != std::string::npos) {
        active_twin_ = std::make_unique<SurgicalCore::HAL::IntraluminalIvusSensorTwin>();
        color_mode_ = SurgicalCore::Renderer::PseudocolorMode::OPTICAL_ATTENUATION;
        modality_palette_ = 3U;
        safety_floor_um_ = 550.0f;
        axial_z_norm_ = 0.50f;   // z ~ 32 (intraluminal eccentric plaque cross-section)
        coronal_y_norm_ = 0.50f; // y ~ 32
        sagittal_x_norm_ = 0.70f; // x ~ 45 (eccentric wall lesion r in [10..20], dx > 2)
    } else {
        active_twin_ = std::make_unique<SurgicalCore::HAL::OctVolumetricSensorTwin>();
        color_mode_ = SurgicalCore::Renderer::PseudocolorMode::DIGITAL_HE;
        modality_palette_ = 0U;
        safety_floor_um_ = 350.0f;
        axial_z_norm_ = 0.29f;   // z ~ 18 (OCT stratified tumor nodule center)
        coronal_y_norm_ = 0.50f; // y ~ 32
        sagittal_x_norm_ = 0.50f;
    }

    // Keep active_twin_ running for continuous multi-frame live streaming (`advance_live_stream_frame()`)
    (void)active_twin_->start();
    SurgicalCore::HAL::SensorFrameHeader hdr{};
    const bool ok = active_twin_->poll_next_frame(hdr);
    if (ok && hdr.zero_copy_data_ptr != nullptr &&
        hdr.data_bytes >= raw_norm_voxels_.size() * sizeof(float)) {
        std::memcpy(base_norm_voxels_.data(),
                    hdr.zero_copy_data_ptr,
                    base_norm_voxels_.size() * sizeof(float));
        raw_norm_voxels_ = base_norm_voxels_;
    }

    syncVolumeFromNormalizedLocked();
    refreshInferenceAndMeshLocked();
}

void MprSliceImageProvider::syncVolumeFromNormalizedLocked() {
    for (uint32_t z = 0; z < kVolumeDim; ++z) {
        for (uint32_t y = 0; y < kVolumeDim; ++y) {
            for (uint32_t x = 0; x < kVolumeDim; ++x) {
                const size_t xyz_idx = flatIndex(x, y, z);
                const float db = mapNormalizedToReflectivityDb(raw_norm_voxels_[xyz_idx]);
                db_xyz_voxels_[xyz_idx] = db;
                volume_.set_voxel(x, y, z, db);
            }
        }
    }
    ++gpu_volume_generation_;
}

void MprSliceImageProvider::refreshInferenceAndMeshLocked() {
    if (onnx_overlay_enabled_.load(std::memory_order_acquire) && onnx_engine_) {
        if (runOnnxSegmentationLocked()) {
            rebuildSdfFieldLocked();
            return;
        }
    }
    onnx_probs_valid_ = false;
    rebuildMarginMeshLocked();
    rebuildSdfFieldLocked();
}

void MprSliceImageProvider::rebuildSdfFieldLocked() {
    const size_t total = static_cast<size_t>(kVolumeDim) * kVolumeDim * kVolumeDim;
    std::vector<float> outside_sq(total, kEdtInfSq);
    std::vector<float> inside_sq(total, kEdtInfSq);

    size_t core_count = 0;
    uint32_t min_floor_z = 48U;
    uint32_t max_core_z = 18U;
    bool has_floor = false;

    for (uint32_t z = 0; z < kVolumeDim; ++z) {
        for (uint32_t y = 0; y < kVolumeDim; ++y) {
            for (uint32_t x = 0; x < kVolumeDim; ++x) {
                const size_t idx = flatIndex(x, y, z);
                const float raw_v = raw_norm_voxels_[idx];
                if (raw_v >= 0.93f) {
                    if (!has_floor || z < min_floor_z) {
                        min_floor_z = z;
                        has_floor = true;
                    }
                }
                const bool is_core = (sampleTumorProbabilityLocked(
                                          static_cast<int>(x),
                                          static_cast<int>(y),
                                          static_cast<int>(z)) >= 0.48f);
                if (is_core) {
                    outside_sq[idx] = 0.0f;
                    ++core_count;
                    if (z > max_core_z) {
                        max_core_z = z;
                    }
                } else {
                    inside_sq[idx] = 0.0f;
                }
            }
        }
    }

    // Fallback central core seed if an imported synthetic volume lacks high-intensity pathology voxels
    if (core_count == 0) {
        for (int z = 26; z <= 36; ++z) {
            for (int y = 26; y <= 36; ++y) {
                for (int x = 26; x <= 36; ++x) {
                    const int dx = x - 31;
                    const int dy = y - 31;
                    const int dz = z - 31;
                    if (dx * dx + dy * dy + dz * dz <= 25) {
                        const size_t idx = flatIndex(
                            static_cast<uint32_t>(x),
                            static_cast<uint32_t>(y),
                            static_cast<uint32_t>(z));
                        outside_sq[idx] = 0.0f;
                        inside_sq[idx]  = kEdtInfSq;
                    }
                }
            }
        }
    }

    compute3dSquaredEdt(outside_sq, kVolumeDim);
    compute3dSquaredEdt(inside_sq, kVolumeDim);

    for (size_t i = 0; i < total; ++i) {
        if (outside_sq[i] == 0.0f) {
            const float din = std::sqrt(std::max(0.0f, inside_sq[i]));
            sdf_um_xyz_[i] = -std::max(0.0f, din - 0.5f) * kClinicalSdfScaleUmPerVoxel;
        } else {
            const float dout = std::sqrt(std::max(0.0f, outside_sq[i]));
            sdf_um_xyz_[i] = std::max(0.0f, dout - 0.5f) * kClinicalSdfScaleUmPerVoxel;
        }
    }

    if (has_floor && min_floor_z > max_core_z) {
        computed_min_sdf_um_ = static_cast<float>(min_floor_z - max_core_z) * kClinicalSdfScaleUmPerVoxel;
    } else {
        computed_min_sdf_um_ = 2200.0f;
    }
    ++gpu_sdf_generation_;
    syncVulkanRendererLocked();
}

void MprSliceImageProvider::syncVulkanRendererLocked() {
    if (!vulkan_renderer_) {
        return;
    }
    vulkan_renderer_->bind_volume(volume_);
    vulkan_renderer_->bind_sdf_volume(
        sdf_um_xyz_.data(), kVolumeDim, kVolumeDim, kVolumeDim, gpu_sdf_generation_);
    vulkan_renderer_->set_modality_palette(modality_palette_);
    vulkan_renderer_->set_sdf_warn_band_um(sdf_warn_band_um_);
    const float phase_t =
        static_cast<float>(stream_frame_index_.load(std::memory_order_relaxed)) * 0.28f;
    const float eff_min_sdf = safety_floor_breached_
        ? std::min(computed_min_sdf_um_, safety_floor_um_ * 0.60f)
        : std::max(computed_min_sdf_um_, safety_floor_um_ + 250.0f);
    vulkan_renderer_->set_sdf_shell_params(
        safety_floor_um_,
        eff_min_sdf,
        armed_state_,
        phase_t);
}

bool MprSliceImageProvider::runOnnxSegmentationLocked() {
    if (!onnx_engine_) {
        return false;
    }

    // Construct [Y][Z][X] SVOVolume input tensor matching micro_unet3d_64.onnx dynamic range
    SurgicalCore::Reconstruction::SVOVolume onnx_input(
        kVolumeDim,
        kVolumeDim,
        kVolumeDim,
        SurgicalCore::Reconstruction::Vec3f{kVoxelPitchUm, kVoxelPitchUm, kVoxelPitchUm});
    float* svo_dst = onnx_input.data();

    uint32_t min_floor_z = 48U;
    uint32_t max_target_z = 20U;
    bool found_floor = false;
    bool found_target = false;

    for (uint32_t z = 0; z < kVolumeDim; ++z) {
        for (uint32_t y = 0; y < kVolumeDim; ++y) {
            const size_t dst_row = (static_cast<size_t>(y) * kVolumeDim + z) * kVolumeDim;
            for (uint32_t x = 0; x < kVolumeDim; ++x) {
                const float v = raw_norm_voxels_[flatIndex(x, y, z)];
                if (v >= 0.93f) {
                    if (!found_floor || z < min_floor_z) {
                        min_floor_z = z;
                        found_floor = true;
                    }
                    svo_dst[dst_row + x] = 20.0f;
                } else {
                    if (z >= 6U && z < 44U && v >= 0.72f) {
                        if (!found_target || z > max_target_z) {
                            max_target_z = z;
                            found_target = true;
                        }
                    }
                    svo_dst[dst_row + x] = v * 85.0f;
                }
            }
        }
    }

    const auto t0 = std::chrono::steady_clock::now();
    const bool seg_ok = onnx_engine_->segment_volume(onnx_input, onnx_prob_map_);
    const auto t1 = std::chrono::steady_clock::now();
    if (!seg_ok) {
        onnx_probs_valid_ = false;
        return false;
    }
    last_onnx_inference_ms_ = std::chrono::duration<double, std::milli>(t1 - t0).count();

    // Suppress 2-voxel conv3d padding boundary ring & deep floor slab
    float* probs = onnx_prob_map_.probabilities();
    for (uint32_t y = 0; y < kVolumeDim; ++y) {
        for (uint32_t z = 0; z < kVolumeDim; ++z) {
            const size_t row = (static_cast<size_t>(y) * kVolumeDim + z) * kVolumeDim;
            if (y < 3U || y >= 61U || z < 3U || z >= 44U) {
                std::fill(probs + row, probs + row + kVolumeDim, 0.0f);
            } else {
                probs[row + 0] = 0.0f;
                probs[row + 1] = 0.0f;
                probs[row + 2] = 0.0f;
                probs[row + 61] = 0.0f;
                probs[row + 62] = 0.0f;
                probs[row + 63] = 0.0f;
            }
        }
    }

    for (uint32_t z = 0; z < kVolumeDim; ++z) {
        for (uint32_t y = 0; y < kVolumeDim; ++y) {
            for (uint32_t x = 0; x < kVolumeDim; ++x) {
                onnx_xyz_probs_[flatIndex(x, y, z)] = onnx_prob_map_.get_probability(x, y, z);
            }
        }
    }
    onnx_probs_valid_ = true;

    margin_mesh_.clear();
    (void)onnx_engine_->extract_margin_mesh(onnx_prob_map_, margin_mesh_);

    const float field_radius_um = 32.0f * kVoxelPitchUm;
    const float floor_z_um = static_cast<float>(min_floor_z) * kVoxelPitchUm;
    SurgicalCore::AI::MarginClearanceReport report{};
    if (clearance_calc_) {
        clearance_calc_->calculate_clearance(margin_mesh_, field_radius_um, floor_z_um, report);
    }

    const float gap_um =
        std::max(0.0f, (static_cast<float>(min_floor_z) - static_cast<float>(max_target_z)) * kVoxelPitchUm);
    if (!margin_mesh_.vertices.empty() &&
        report.overall_min_clearance_um > 0.0f &&
        report.overall_min_clearance_um < field_radius_um) {
        last_onnx_min_sdf_um_ = std::min(report.overall_min_clearance_um, gap_um);
    } else {
        last_onnx_min_sdf_um_ = gap_um;
    }

    if (margin_mesh_.vertices.empty()) {
        rebuildMarginMeshLocked();
    }
    return true;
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

float MprSliceImageProvider::sampleTumorProbabilityLocked(int x, int y, int z) const noexcept {
    const int cx = std::clamp(x, 0, static_cast<int>(kVolumeDim) - 1);
    const int cy = std::clamp(y, 0, static_cast<int>(kVolumeDim) - 1);
    const int cz = std::clamp(z, 0, static_cast<int>(kVolumeDim) - 1);
    const size_t idx = flatIndex(
        static_cast<uint32_t>(cx),
        static_cast<uint32_t>(cy),
        static_cast<uint32_t>(cz));
    if (onnx_probs_valid_) {
        const float onnx_p = onnx_xyz_probs_[idx];
        const float raw_v = raw_norm_voxels_[idx];
        if (raw_v >= 0.93f) {
            return 0.0f;
        }
        const float heuristic_p = (raw_v >= 0.72f) ? 0.75f : 0.0f;
        return std::max(onnx_p, heuristic_p * 0.70f);
    }
    const float v = raw_norm_voxels_[idx];
    return (v >= 0.72f && v < 0.93f) ? 1.0f : 0.0f;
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
    if (view_raw == "volume3d" || view_raw == "projection" || view_raw == "mip" ||
        view_raw == "3d" || view_raw == "volume") {
        view_key = "projection";
    } else if (view_raw == "coronal" || view_raw == "xz") {
        view_key = "coronal";
    } else if (view_raw == "sagittal" || view_raw == "yz") {
        view_key = "sagittal";
    } else {
        view_key = "axial";
    }

    if (query.hasQueryItem(QStringLiteral("advance"))) {
        const QString adv = query.queryItemValue(QStringLiteral("advance"));
        if (adv == QStringLiteral("1") || adv.compare(QStringLiteral("true"), Qt::CaseInsensitive) == 0) {
            (void)advance_live_stream_frame();
        }
    }

    std::lock_guard<std::mutex> lock(mutex_);

    int out_w = static_cast<int>(default_width_);
    int out_h = static_cast<int>(default_height_);
    if (requestedSize.width() > 0 && requestedSize.height() > 0) {
        out_w = std::clamp(requestedSize.width(), 64, 3840);
        out_h = std::clamp(requestedSize.height(), 64, 2160);
    }
    if (query.hasQueryItem(QStringLiteral("w"))) {
        out_w = std::clamp(query.queryItemValue(QStringLiteral("w")).toInt(), 64, 3840);
    }
    if (query.hasQueryItem(QStringLiteral("h"))) {
        out_h = std::clamp(query.queryItemValue(QStringLiteral("h")).toInt(), 64, 2160);
    }
    if (size != nullptr) {
        *size = QSize(out_w, out_h);
    }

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
    float active_floor_um = safety_floor_um_;

    if (query.hasQueryItem(QStringLiteral("floor_um"))) {
        active_floor_um = std::clamp(query.queryItemValue(QStringLiteral("floor_um")).toFloat(), 50.0f, 3200.0f);
    }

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

#if defined(__APPLE__) && defined(SURGICAL_CORE_HAS_METAL_GPU)
    if (metal_gpu_ && metal_gpu_->is_available()) {
        const SurgicalCore::Renderer::Vec3f pitch_vec{kVoxelPitchUm, kVoxelPitchUm, kVoxelPitchUm};
        const bool vol_ok = metal_gpu_->upload_xyz_volume(
            db_xyz_voxels_.data(),
            kVolumeDim,
            kVolumeDim,
            kVolumeDim,
            pitch_vec,
            gpu_volume_generation_);
        const bool sdf_ok = metal_gpu_->upload_sdf_um_volume(
            sdf_um_xyz_.data(),
            kVolumeDim,
            kVolumeDim,
            kVolumeDim,
            gpu_sdf_generation_);

        if (vol_ok && sdf_ok) {
            QImage gpu_img(out_w, out_h, QImage::Format_RGBA8888);
            const float phase_t =
                static_cast<float>(stream_frame_index_.load(std::memory_order_relaxed)) * 0.28f;
            const float eff_min_sdf = alert_active
                ? std::min(computed_min_sdf_um_, active_floor_um * 0.60f)
                : std::max(computed_min_sdf_um_, active_floor_um + 250.0f);
            const uint32_t eff_armed = alert_active ? 2U : (armed_state_ ? 1U : 0U);
            double gpu_ms = 0.0;
            bool dispatched = false;

            if (view_key == "projection") {
                SurgicalCore::Renderer::Metal::MetalRaymarchParams mp{};
                mp.render_config.width = static_cast<uint32_t>(out_w);
                mp.render_config.height = static_cast<uint32_t>(out_h);
                mp.render_config.ray_step_size_um = 8.5f;
                mp.render_config.max_steps_per_ray = 160U;
                mp.render_config.early_termination_alpha = 0.97f;
                mp.render_config.background_color = SurgicalCore::Renderer::ColorRGBA8{8, 15, 30, 255};
                mp.slice_plane.enabled = false;
                mp.slice_plane.render_cross_section_only = false;

                const float rx_rad = rx_deg * (kPi / 180.0f);
                const float ry_rad = ry_deg * (kPi / 180.0f);
                const float orbit_r = 1650.0f;
                const float cos_x = std::cos(rx_rad);
                mp.camera.target = {kCubeHalfUm, kCubeHalfUm, kCubeHalfUm};
                mp.camera.eye = {
                    kCubeHalfUm + orbit_r * cos_x * std::sin(ry_rad),
                    kCubeHalfUm - orbit_r * std::sin(rx_rad),
                    kCubeHalfUm - orbit_r * cos_x * std::cos(ry_rad)
                };
                mp.camera.up = {0.0f, -1.0f, 0.0f};
                mp.camera.fov_y_degrees = 42.0f;

                mp.modality_palette     = modality_palette_;
                mp.use_modality_palette = true;
                mp.enable_sdf_shells    = true;
                mp.safety_floor_um      = active_floor_um;
                mp.min_sdf_um           = eff_min_sdf;
                mp.armed_state          = eff_armed;
                mp.time_phase           = phase_t;
                mp.write_depth_buffer   = false;

                if (gpu_img.bytesPerLine() == out_w * 4) {
                    dispatched = metal_gpu_->dispatch_raymarch_rgba8(mp, gpu_img.bits(), &gpu_ms);
                } else {
                    std::vector<uint8_t> tight(static_cast<size_t>(out_w) * static_cast<size_t>(out_h) * 4U);
                    dispatched = metal_gpu_->dispatch_raymarch_rgba8(mp, tight.data(), &gpu_ms);
                    if (dispatched) {
                        for (int y = 0; y < out_h; ++y) {
                            std::memcpy(
                                gpu_img.scanLine(y),
                                tight.data() + static_cast<size_t>(y) * static_cast<size_t>(out_w) * 4U,
                                static_cast<size_t>(out_w) * 4U);
                        }
                    }
                }
                if (dispatched) {
                    overlayProjectionHudLocked(gpu_img, rx_deg, ry_deg, (eff_min_sdf < active_floor_um));
                }
            } else {
                SurgicalCore::Renderer::Metal::MetalMprSliceParams sp{};
                sp.width            = static_cast<uint32_t>(out_w);
                sp.height           = static_cast<uint32_t>(out_h);
                sp.modality_palette = modality_palette_;
                sp.enable_sdf_rings = true;
                sp.safety_floor_um  = active_floor_um;
                sp.min_sdf_um       = eff_min_sdf;
                sp.armed_state      = eff_armed;
                sp.time_phase       = phase_t;
                sp.background_color = SurgicalCore::Renderer::ColorRGBA8{8, 15, 30, 255};

                if (view_key == "coronal") {
                    sp.plane_axis       = 1U;
                    sp.slice_norm       = slice_y;
                    sp.crosshair_u_norm = slice_x;
                    sp.crosshair_v_norm = slice_z;
                } else if (view_key == "sagittal") {
                    sp.plane_axis       = 2U;
                    sp.slice_norm       = slice_x;
                    sp.crosshair_u_norm = slice_y;
                    sp.crosshair_v_norm = slice_z;
                } else {
                    sp.plane_axis       = 0U;
                    sp.slice_norm       = slice_z;
                    sp.crosshair_u_norm = slice_x;
                    sp.crosshair_v_norm = slice_y;
                }

                if (gpu_img.bytesPerLine() == out_w * 4) {
                    dispatched = metal_gpu_->dispatch_mpr_slice_rgba8(sp, gpu_img.bits(), &gpu_ms);
                } else {
                    std::vector<uint8_t> tight(static_cast<size_t>(out_w) * static_cast<size_t>(out_h) * 4U);
                    dispatched = metal_gpu_->dispatch_mpr_slice_rgba8(sp, tight.data(), &gpu_ms);
                    if (dispatched) {
                        for (int y = 0; y < out_h; ++y) {
                            std::memcpy(
                                gpu_img.scanLine(y),
                                tight.data() + static_cast<size_t>(y) * static_cast<size_t>(out_w) * 4U,
                                static_cast<size_t>(out_w) * 4U);
                        }
                    }
                }
            }

            if (dispatched) {
                last_gpu_frame_ms_.store(gpu_ms, std::memory_order_release);
                rendered_frames_.fetch_add(1, std::memory_order_relaxed);
                return gpu_img;
            }
        }
    }
#endif

#if defined(SURGICAL_CORE_NATIVE_VULKAN_LINKED)
    if (view_key == "projection" && vulkan_renderer_ && vulkan_renderer_->is_vulkan_compute_ready()) {
        syncVulkanRendererLocked();
        SurgicalCore::Renderer::RenderConfig vk_cfg{};
        vk_cfg.width = static_cast<uint32_t>(out_w);
        vk_cfg.height = static_cast<uint32_t>(out_h);
        vk_cfg.ray_step_size_um = 8.5f;
        vk_cfg.max_steps_per_ray = 160U;
        vk_cfg.early_termination_alpha = 0.97f;
        vk_cfg.color_mode = color_mode_;
        vk_cfg.enable_ai_margin_overlay = true;
        vk_cfg.background_color = SurgicalCore::Renderer::ColorRGBA8{8, 15, 30, 255};

        SurgicalCore::Renderer::Camera3D vk_cam{};
        const float rx_rad = rx_deg * (kPi / 180.0f);
        const float ry_rad = ry_deg * (kPi / 180.0f);
        const float orbit_r = 1650.0f;
        const float cos_x = std::cos(rx_rad);
        vk_cam.target = {kCubeHalfUm, kCubeHalfUm, kCubeHalfUm};
        vk_cam.eye = {
            kCubeHalfUm + orbit_r * cos_x * std::sin(ry_rad),
            kCubeHalfUm - orbit_r * std::sin(rx_rad),
            kCubeHalfUm - orbit_r * cos_x * std::cos(ry_rad)
        };
        vk_cam.up = {0.0f, -1.0f, 0.0f};
        vk_cam.fov_y_degrees = 42.0f;

        SurgicalCore::Renderer::SlicePlane vk_plane{};
        vk_plane.enabled = false;
        vk_plane.render_cross_section_only = false;

        vulkan_renderer_->set_config(vk_cfg);
        vulkan_renderer_->set_camera(vk_cam);
        vulkan_renderer_->set_slice_plane(vk_plane);
        const float phase_t =
            static_cast<float>(stream_frame_index_.load(std::memory_order_relaxed)) * 0.28f;
        const float eff_min_sdf = alert_active
            ? std::min(computed_min_sdf_um_, active_floor_um * 0.60f)
            : std::max(computed_min_sdf_um_, active_floor_um + 250.0f);
        vulkan_renderer_->set_sdf_shell_params(active_floor_um, eff_min_sdf, armed_state_, phase_t);

        SurgicalCore::Renderer::Framebuffer vk_fb(vk_cfg.width, vk_cfg.height);
        if (vulkan_renderer_->render_frame(vk_fb)) {
            QImage vk_img(out_w, out_h, QImage::Format_RGBA8888);
            for (int y = 0; y < out_h; ++y) {
                std::memcpy(
                    vk_img.scanLine(y),
                    vk_fb.data() + static_cast<size_t>(y) * static_cast<size_t>(out_w),
                    static_cast<size_t>(out_w) * sizeof(SurgicalCore::Renderer::ColorRGBA8));
            }
            overlayProjectionHudLocked(vk_img, rx_deg, ry_deg, (eff_min_sdf < active_floor_um));
            last_gpu_frame_ms_.store(
                static_cast<double>(vulkan_renderer_->get_telemetry().frame_time_ms),
                std::memory_order_release);
            rendered_frames_.fetch_add(1, std::memory_order_relaxed);
            return vk_img;
        }
    }
#endif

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

    auto evalTumorProb = [&](int px, int py) noexcept -> float {
        const int u_vox = std::clamp((px * static_cast<int>(kVolumeDim)) / std::max(1, w),
                                     0,
                                     static_cast<int>(kVolumeDim) - 1);
        const int v_vox = std::clamp((py * static_cast<int>(kVolumeDim)) / std::max(1, h),
                                     0,
                                     static_cast<int>(kVolumeDim) - 1);
        if (view_key == "coronal") {
            return sampleTumorProbabilityLocked(u_vox, fixed_idx, v_vox);
        }
        if (view_key == "sagittal") {
            return sampleTumorProbabilityLocked(fixed_idx, u_vox, v_vox);
        }
        return sampleTumorProbabilityLocked(u_vox, v_vox, fixed_idx);
    };

    const uint8_t tumor_r = alert_active ? 245U : 16U;
    const uint8_t tumor_g = alert_active ? 158U : 225U;
    const uint8_t tumor_b = alert_active ? 11U  : 145U;

    // 1. Pixel-accurate Tumor Margin Contour (ONNX probability or phantom iso-level) & d_SDF Safety-Floor Boundary
    for (int py = 1; py < h - 1; ++py) {
        uint8_t* row_ptr = img.scanLine(py);
        for (int px = 1; px < w - 1; ++px) {
            const float c = evalField(px, py);
            const float tp = evalTumorProb(px, py);
            const bool c_floor = (c >= 0.93f);
            const bool c_tumor = !c_floor && (tp >= 0.48f);

            const int px_l = px - 2 < 0 ? 0 : px - 2;
            const int px_r = px + 2 >= w ? w - 1 : px + 2;
            const int py_u = py - 2 < 0 ? 0 : py - 2;
            const int py_d = py + 2 >= h ? h - 1 : py + 2;

            const float n0 = evalField(px_l, py);
            const float n1 = evalField(px_r, py);
            const float n2 = evalField(px, py_u);
            const float n3 = evalField(px, py_d);

            if (c_floor) {
                const bool edge_floor = (n0 < 0.93f) || (n1 < 0.93f) || (n2 < 0.93f) || (n3 < 0.93f);
                if (edge_floor) {
                    row_ptr[px * 4 + 0] = 244U;
                    row_ptr[px * 4 + 1] = 63U;
                    row_ptr[px * 4 + 2] = 94U;
                    row_ptr[px * 4 + 3] = 255U;
                } else if (((px + py) % 9) == 0) {
                    row_ptr[px * 4 + 0] = static_cast<uint8_t>((row_ptr[px * 4 + 0] + 220U) / 2U);
                    row_ptr[px * 4 + 1] = static_cast<uint8_t>(row_ptr[px * 4 + 1] / 2U);
                    row_ptr[px * 4 + 2] = static_cast<uint8_t>((row_ptr[px * 4 + 2] + 80U) / 2U);
                }
            } else if (c_tumor) {
                const bool edge_tumor =
                    (evalTumorProb(px_l, py) < 0.48f) ||
                    (evalTumorProb(px_r, py) < 0.48f) ||
                    (evalTumorProb(px, py_u) < 0.48f) ||
                    (evalTumorProb(px, py_d) < 0.48f);
                if (edge_tumor) {
                    row_ptr[px * 4 + 0] = tumor_r;
                    row_ptr[px * 4 + 1] = tumor_g;
                    row_ptr[px * 4 + 2] = tumor_b;
                    row_ptr[px * 4 + 3] = 255U;
                } else if (onnx_probs_valid_ && tp >= 0.65f) {
                    // Subtle ONNX tumor probability heatmap tint inside segmented iso-contour
                    row_ptr[px * 4 + 0] = static_cast<uint8_t>((row_ptr[px * 4 + 0] * 3U + tumor_r) / 4U);
                    row_ptr[px * 4 + 1] = static_cast<uint8_t>((row_ptr[px * 4 + 1] * 3U + tumor_g) / 4U);
                    row_ptr[px * 4 + 2] = static_cast<uint8_t>((row_ptr[px * 4 + 2] * 3U + tumor_b) / 4U);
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

    if (!is_hardware_gpu_active()) {
        // Fallback 3D Tumor Margin Iso-Contour Ellipsoid Rings when CPU renderer is active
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
