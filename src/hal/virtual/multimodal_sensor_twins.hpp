#pragma once

#include "sensor_driver_interface.hpp"
#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace SurgicalCore::HAL {

class VirtualSensorTwinBase : public IVirtualSensorTwin {
public:
    static constexpr uint32_t kVolDim = 64;
    static constexpr size_t   kVoxelCount = static_cast<size_t>(kVolDim) * kVolDim * kVolDim;

    VirtualSensorTwinBase(
        std::string name,
        SensorModality modality,
        uint32_t rate_hz,
        bool volumetric,
        std::array<float, 3> voxel_um = {39.0f, 39.0f, 15.0f});

    ~VirtualSensorTwinBase() override = default;

    [[nodiscard]] std::string driver_name() const override { return name_; }
    [[nodiscard]] SensorModality modality() const noexcept override { return modality_; }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override { return rate_hz_; }
    [[nodiscard]] bool is_volumetric() const noexcept override { return volumetric_; }

    bool start() override;
    void stop() override;
    [[nodiscard]] bool is_running() const noexcept override;

    bool poll_next_frame(SensorFrameHeader& out_frame) override;

    // Deterministic fault injection hooks
    void inject_motion_spike_um(float dx_um, float dy_um, float dz_um) override;
    void inject_confidence_dropout(float conf) override;
    void inject_force_spike_n(float force_n) override;
    void inject_ecg_window_state(bool in_window) override;
    void clear_fault_injections() override;

protected:
    virtual void synthesize_base_volume(std::vector<float>& volume) = 0;

    [[nodiscard]] static constexpr size_t voxel_idx(uint32_t z, uint32_t y, uint32_t x) noexcept {
        return (static_cast<size_t>(z) * kVolDim + static_cast<size_t>(y)) * kVolDim + static_cast<size_t>(x);
    }

    void initialize_phantom();

private:
    std::string          name_;
    SensorModality       modality_;
    uint32_t             rate_hz_;
    bool                 volumetric_;
    std::array<float, 3> voxel_um_;

    std::atomic<bool>     running_{false};
    std::atomic<uint64_t> frame_seq_{0};

    std::atomic<float> injected_dx_um_{0.0f};
    std::atomic<float> injected_dy_um_{0.0f};
    std::atomic<float> injected_dz_um_{0.0f};
    std::atomic<float> injected_confidence_{0.99f};
    std::atomic<float> injected_force_n_{0.35f};
    std::atomic<bool>  injected_ecg_ok_{true};

    std::vector<float> base_phantom_;
    std::array<std::vector<float>, 2> zero_copy_slabs_;
};

/// 1. Swept-Source Volumetric OCT Twin (64x64x64 stratified tumor nodule + basal nerve floor)
class OctVolumetricSensorTwin final : public VirtualSensorTwinBase {
public:
    OctVolumetricSensorTwin();

protected:
    void synthesize_base_volume(std::vector<float>& volume) override;
};

/// 2. 3D Phased-Array Ultrasound Twin (64x64x64 deep acoustic tumor + pulsatile vessel floor)
class Ultrasound3DSensorTwin final : public VirtualSensorTwinBase {
public:
    Ultrasound3DSensorTwin();

protected:
    void synthesize_base_volume(std::vector<float>& volume) override;
};

/// 3. Stereo RGB-D + 5-ALA PpIX Hyperspectral Fluorescence Twin (64x64x64 glioma hotspot + sulcal floor)
class FluorescenceRgbdSensorTwin final : public VirtualSensorTwinBase {
public:
    FluorescenceRgbdSensorTwin();

protected:
    void synthesize_base_volume(std::vector<float>& volume) override;
};

/// 4. Intraluminal Rotational IVUS / Catheter Twin (64x64x64 cylindrical lumen + eccentric wall lesion)
class IntraluminalIvusSensorTwin final : public VirtualSensorTwinBase {
public:
    IntraluminalIvusSensorTwin();

protected:
    void synthesize_base_volume(std::vector<float>& volume) override;
};

/// 5. High-Rate 6-DoF Optical Tracking Camera Twin (250 Hz rigid tool/tissue pose & confidence)
class OpticalTracker6DSensorTwin final : public VirtualSensorTwinBase {
public:
    OpticalTracker6DSensorTwin();

protected:
    void synthesize_base_volume(std::vector<float>& volume) override;
};

/// 6. High-Rate Contact Force & Cardiac ECG R-Wave Synchronization Twin (1000 Hz telemetry)
class ForceEcgTelemetryTwin final : public VirtualSensorTwinBase {
public:
    ForceEcgTelemetryTwin();

protected:
    void synthesize_base_volume(std::vector<float>& volume) override;
};

} // namespace SurgicalCore::HAL
