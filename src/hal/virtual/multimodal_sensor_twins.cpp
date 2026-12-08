#include "multimodal_sensor_twins.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>

namespace SurgicalCore::HAL {

VirtualSensorTwinBase::VirtualSensorTwinBase(
    std::string name,
    SensorModality modality,
    uint32_t rate_hz,
    bool volumetric,
    std::array<float, 3> voxel_um)
    : name_(std::move(name)),
      modality_(modality),
      rate_hz_(rate_hz),
      volumetric_(volumetric),
      voxel_um_(voxel_um)
{
}

void VirtualSensorTwinBase::initialize_phantom() {
    if (!volumetric_) {
        return;
    }
    base_phantom_.assign(kVoxelCount, 0.0f);
    synthesize_base_volume(base_phantom_);
    zero_copy_slabs_[0] = base_phantom_;
    zero_copy_slabs_[1] = base_phantom_;
}

bool VirtualSensorTwinBase::start() {
    running_.store(true, std::memory_order_release);
    return true;
}

void VirtualSensorTwinBase::stop() {
    running_.store(false, std::memory_order_release);
}

bool VirtualSensorTwinBase::is_running() const noexcept {
    return running_.load(std::memory_order_acquire);
}

void VirtualSensorTwinBase::inject_motion_spike_um(float dx_um, float dy_um, float dz_um) {
    injected_dx_um_.store(dx_um, std::memory_order_release);
    injected_dy_um_.store(dy_um, std::memory_order_release);
    injected_dz_um_.store(dz_um, std::memory_order_release);
}

void VirtualSensorTwinBase::inject_confidence_dropout(float conf) {
    injected_confidence_.store(std::clamp(conf, 0.0f, 1.0f), std::memory_order_release);
}

void VirtualSensorTwinBase::inject_force_spike_n(float force_n) {
    injected_force_n_.store(std::max(0.0f, force_n), std::memory_order_release);
}

void VirtualSensorTwinBase::inject_ecg_window_state(bool in_window) {
    injected_ecg_ok_.store(in_window, std::memory_order_release);
}

void VirtualSensorTwinBase::clear_fault_injections() {
    injected_dx_um_.store(0.0f, std::memory_order_release);
    injected_dy_um_.store(0.0f, std::memory_order_release);
    injected_dz_um_.store(0.0f, std::memory_order_release);
    injected_confidence_.store(0.99f, std::memory_order_release);
    injected_force_n_.store(0.35f, std::memory_order_release);
    injected_ecg_ok_.store(true, std::memory_order_release);
}

bool VirtualSensorTwinBase::poll_next_frame(SensorFrameHeader& out_frame) {
    if (!is_running()) {
        return false;
    }

    const uint64_t seq = frame_seq_.fetch_add(1, std::memory_order_acq_rel);
    const uint64_t now_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );

    SensorFrameHeader hdr{};
    hdr.hw_timestamp_ns = now_ns;
    hdr.frame_seq = seq;
    hdr.modality = modality_;
    hdr.dtype_code = static_cast<uint8_t>(SensorDType::FLOAT32);
    hdr.ecg_rwave_in_window = injected_ecg_ok_.load(std::memory_order_acquire);

    const float dx = injected_dx_um_.load(std::memory_order_acquire);
    const float dy = injected_dy_um_.load(std::memory_order_acquire);
    const float dz = injected_dz_um_.load(std::memory_order_acquire);
    hdr.pose_delta_um[0] = dx;
    hdr.pose_delta_um[1] = dy;
    hdr.pose_delta_um[2] = dz;

    // Populate rigid 4x4 homogeneous sensor-to-world matrix (translation in mm in [3],[7],[11])
    hdr.T_sensor_to_world[0]  = 1.0f;
    hdr.T_sensor_to_world[3]  = dx * 1.0e-3f;
    hdr.T_sensor_to_world[5]  = 1.0f;
    hdr.T_sensor_to_world[7]  = dy * 1.0e-3f;
    hdr.T_sensor_to_world[10] = 1.0f;
    hdr.T_sensor_to_world[11] = dz * 1.0e-3f;
    hdr.T_sensor_to_world[15] = 1.0f;

    hdr.confidence = injected_confidence_.load(std::memory_order_acquire);
    hdr.force_newtons = injected_force_n_.load(std::memory_order_acquire);

    if (volumetric_) {
        hdr.dims[0] = kVolDim;
        hdr.dims[1] = kVolDim;
        hdr.dims[2] = kVolDim;
        hdr.dims[3] = 1;
        hdr.voxel_um[0] = voxel_um_[0];
        hdr.voxel_um[1] = voxel_um_[1];
        hdr.voxel_um[2] = voxel_um_[2];

        auto& slab = zero_copy_slabs_[seq & 1ULL];
        const float phase_mod = 0.002f * std::sin(static_cast<float>(seq) * 0.25f);
        // Apply deterministic micro-breathing modulation on central slice while keeping zero-copy pointer stable
        const size_t mid_offset = voxel_idx(24, 0, 0);
        for (size_t i = 0; i < kVolDim * kVolDim; ++i) {
            slab[mid_offset + i] = std::clamp(base_phantom_[mid_offset + i] + phase_mod, 0.0f, 1.0f);
        }

        hdr.zero_copy_data_ptr = slab.data();
        hdr.data_bytes = slab.size() * sizeof(float);
    } else {
        hdr.dims[0] = 0;
        hdr.dims[1] = 0;
        hdr.dims[2] = 0;
        hdr.dims[3] = 0;
        hdr.zero_copy_data_ptr = nullptr;
        hdr.data_bytes = 0;
    }

    out_frame = hdr;
    return true;
}

// ---------------------------------------------------------------------------
// 1. OctVolumetricSensorTwin
// ---------------------------------------------------------------------------
OctVolumetricSensorTwin::OctVolumetricSensorTwin()
    : VirtualSensorTwinBase("SweptSource_OCT_1310nm_Twin",
                            SensorModality::OCT_VOLUMETRIC,
                            100,
                            true,
                            {39.0f, 39.0f, 15.0f})
{
    initialize_phantom();
}

void OctVolumetricSensorTwin::synthesize_base_volume(std::vector<float>& volume) {
    for (uint32_t z = 0; z < kVolDim; ++z) {
        for (uint32_t y = 0; y < kVolDim; ++y) {
            for (uint32_t x = 0; x < kVolDim; ++x) {
                const float fx = (static_cast<float>(x) - 32.0f) / 14.0f;
                const float fy = (static_cast<float>(y) - 32.0f) / 14.0f;
                const float fz = (static_cast<float>(z) - 18.0f) / 9.0f;
                const float r2 = fx * fx + fy * fy + fz * fz;

                float val = 0.04f; // Air / coupling medium above tissue surface
                if (z >= 46) {
                    // Critical basal / perineural safety floor
                    val = 0.96f;
                } else if (r2 <= 1.0f && z >= 8) {
                    // Hyper-scattering malignant tumor nodule
                    val = 0.86f - 0.06f * r2;
                } else if (z >= 8) {
                    // Healthy stratified stroma with optical beer-lambert attenuation
                    val = 0.36f * std::exp(-0.015f * static_cast<float>(z - 8));
                }
                volume[voxel_idx(z, y, x)] = std::clamp(val, 0.0f, 1.0f);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 2. Ultrasound3DSensorTwin
// ---------------------------------------------------------------------------
Ultrasound3DSensorTwin::Ultrasound3DSensorTwin()
    : VirtualSensorTwinBase("PhasedArray_3D_Ultrasound_Twin",
                            SensorModality::ULTRASOUND_3D_PA,
                            60,
                            true,
                            {250.0f, 250.0f, 250.0f})
{
    initialize_phantom();
}

void Ultrasound3DSensorTwin::synthesize_base_volume(std::vector<float>& volume) {
    for (uint32_t z = 0; z < kVolDim; ++z) {
        for (uint32_t y = 0; y < kVolDim; ++y) {
            for (uint32_t x = 0; x < kVolDim; ++x) {
                const float dx_t = static_cast<float>(x) - 32.0f;
                const float dy_t = static_cast<float>(y) - 32.0f;
                const float dz_t = static_cast<float>(z) - 25.0f;
                const float dist_tumor_sq = dx_t * dx_t + dy_t * dy_t + dz_t * dz_t;

                // Critical hepatic/renal vessel trunk running along X at (y=32, z=50, r=6)
                const float dy_v = static_cast<float>(y) - 32.0f;
                const float dz_v = static_cast<float>(z) - 50.0f;
                const float dist_vessel_sq = dy_v * dy_v + dz_v * dz_v;

                // Deterministic acoustic speckle texture
                const uint32_t hash = (x * 73856093U) ^ (y * 19349663U) ^ (z * 83492791U);
                const float speckle = 0.04f * (static_cast<float>(hash & 0xFFU) / 255.0f);

                float val = 0.26f + speckle;
                if (dist_vessel_sq <= 36.0f) {
                    val = 0.97f; // High-priority vascular safety boundary
                } else if (dist_tumor_sq <= 144.0f) {
                    val = 0.83f + 0.5f * speckle; // Acoustic tumor target
                }
                volume[voxel_idx(z, y, x)] = std::clamp(val, 0.0f, 1.0f);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 3. FluorescenceRgbdSensorTwin
// ---------------------------------------------------------------------------
FluorescenceRgbdSensorTwin::FluorescenceRgbdSensorTwin()
    : VirtualSensorTwinBase("StereoRGBD_5ALA_Fluorescence_Twin",
                            SensorModality::FLUORESCENCE_HYPER,
                            60,
                            true,
                            {150.0f, 150.0f, 150.0f})
{
    initialize_phantom();
}

void FluorescenceRgbdSensorTwin::synthesize_base_volume(std::vector<float>& volume) {
    for (uint32_t z = 0; z < kVolDim; ++z) {
        for (uint32_t y = 0; y < kVolDim; ++y) {
            for (uint32_t x = 0; x < kVolDim; ++x) {
                // Curved cortical surface elevation z_surf(x,y)
                const float cx = (static_cast<float>(x) - 32.0f) * 0.08f;
                const float cy = (static_cast<float>(y) - 32.0f) * 0.08f;
                const float z_surf = 10.0f + 2.5f * (cx * cx + cy * cy);

                const float dx = static_cast<float>(x) - 30.0f;
                const float dy = static_cast<float>(y) - 34.0f;
                const float dz = static_cast<float>(z) - 20.0f;
                const float ppix_r2 = (dx * dx) / 169.0f + (dy * dy) / 144.0f + (dz * dz) / 81.0f;

                float val = 0.02f;
                if (z >= 48) {
                    val = 0.95f; // Eloquent subcortical tract / sulcal vessel floor
                } else if (static_cast<float>(z) >= z_surf) {
                    if (ppix_r2 <= 1.0f) {
                        val = 0.91f - 0.08f * ppix_r2; // 635 nm PpIX fluorescence tumor hotspot
                    } else {
                        val = 0.24f; // Normal cortical parenchyma
                    }
                }
                volume[voxel_idx(z, y, x)] = std::clamp(val, 0.0f, 1.0f);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 4. IntraluminalIvusSensorTwin
// ---------------------------------------------------------------------------
IntraluminalIvusSensorTwin::IntraluminalIvusSensorTwin()
    : VirtualSensorTwinBase("Intraluminal_Rotational_IVUS_Twin",
                            SensorModality::ULTRASOUND_3D_PA,
                            50,
                            true,
                            {80.0f, 80.0f, 80.0f})
{
    initialize_phantom();
}

void IntraluminalIvusSensorTwin::synthesize_base_volume(std::vector<float>& volume) {
    for (uint32_t z = 0; z < kVolDim; ++z) {
        for (uint32_t y = 0; y < kVolDim; ++y) {
            for (uint32_t x = 0; x < kVolDim; ++x) {
                const float dx = static_cast<float>(x) - 32.0f;
                const float dy = static_cast<float>(y) - 32.0f;
                const float r = std::sqrt(dx * dx + dy * dy);

                float val = 0.05f; // Catheter lumen
                if (r >= 24.0f) {
                    val = 0.96f; // Outer adventitia / transmural perforation floor
                } else if (r >= 10.0f && r < 20.0f && dx > 2.0f && z >= 12 && z <= 52) {
                    val = 0.87f; // Eccentric intraluminal lesion / plaque target
                } else if (r >= 10.0f) {
                    val = 0.34f; // Healthy vessel media wall
                }
                volume[voxel_idx(z, y, x)] = std::clamp(val, 0.0f, 1.0f);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 5. OpticalTracker6DSensorTwin
// ---------------------------------------------------------------------------
OpticalTracker6DSensorTwin::OpticalTracker6DSensorTwin()
    : VirtualSensorTwinBase("Stereo_IR_OpticalTracker6D_Twin",
                            SensorModality::OPTICAL_TRACKER_6D,
                            250,
                            false)
{
}

void OpticalTracker6DSensorTwin::synthesize_base_volume(std::vector<float>& volume) {
    volume.clear();
}

// ---------------------------------------------------------------------------
// 6. ForceEcgTelemetryTwin
// ---------------------------------------------------------------------------
ForceEcgTelemetryTwin::ForceEcgTelemetryTwin()
    : VirtualSensorTwinBase("TriAxial_Force_CardiacECG_Twin",
                            SensorModality::FORCE_BIO_TELEMETRY,
                            1000,
                            false)
{
}

void ForceEcgTelemetryTwin::synthesize_base_volume(std::vector<float>& volume) {
    volume.clear();
}

} // namespace SurgicalCore::HAL
