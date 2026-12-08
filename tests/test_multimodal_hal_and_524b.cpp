#include "actuator_driver_interface.hpp"
#include "blackbox_524b_recorder.hpp"
#include "fpga_bus_interface.hpp"
#include "multimodal_actuator_drivers.hpp"
#include "multimodal_sensor_twins.hpp"
#include "onnx_container_guard.hpp"
#include "sensor_driver_interface.hpp"
#include "sensor_multiplexer_ring.hpp"
#include "virtual_fpga_bus.hpp"

#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

using namespace SurgicalCore::HAL;
using namespace SurgicalCore::AI;
using namespace SurgicalCore::Safety;

namespace {

void test_multimodal_sensor_twins_and_ring() {
    std::cout << "[TEST 1] Multi-Modal Virtual Sensor Twins & 8-Slot SensorMultiplexerRing...\n";

    static_assert(sizeof(SensorFrameHeader) <= 192, "SensorFrameHeader <= 192B");
    static_assert(alignof(SensorFrameHeader) == 64, "SensorFrameHeader 64B aligned");

    auto oct_twin   = std::make_shared<OctVolumetricSensorTwin>();
    auto us3d_twin  = std::make_shared<Ultrasound3DSensorTwin>();
    auto fluo_twin  = std::make_shared<FluorescenceRgbdSensorTwin>();
    auto ivus_twin  = std::make_shared<IntraluminalIvusSensorTwin>();
    auto track_twin = std::make_shared<OpticalTracker6DSensorTwin>();
    auto force_twin = std::make_shared<ForceEcgTelemetryTwin>();

    SensorMultiplexerRing ring;
    assert(ring.register_sensor(0, oct_twin));
    assert(ring.register_sensor(1, us3d_twin));
    assert(ring.register_sensor(2, fluo_twin));
    assert(ring.register_sensor(3, ivus_twin));
    assert(ring.register_sensor(4, track_twin));
    assert(ring.register_sensor(5, force_twin));
    assert(!ring.register_sensor(8, oct_twin)); // Out-of-range slot rejected
    assert(ring.active_slot_mask() == 0x3FU);

    assert(ring.start_all());
    const uint32_t ingested = ring.poll_and_fuse_tick();
    assert(ingested == 6U);

    const auto snap = ring.get_fused_snapshot();
    assert(snap.active_slot_count == 6U);
    assert(snap.has_volumetric_frame);
    assert(snap.has_secondary_volume);
    assert(snap.primary_volume.dims[0] == 64U &&
           snap.primary_volume.dims[1] == 64U &&
           snap.primary_volume.dims[2] == 64U);
    assert(snap.primary_volume.data_bytes == 64ULL * 64ULL * 64ULL * sizeof(float));
    assert(snap.primary_volume.zero_copy_data_ptr != nullptr);
    assert(snap.ecg_rwave_in_window);
    assert(snap.min_tracking_confidence > 0.95f);

    // Verify synthesized 64x64x64 OCT anatomy has distinct tumor nodule vs basal safety floor
    const auto* oct_vol = static_cast<const float*>(snap.primary_volume.zero_copy_data_ptr);
    const float air_voxel   = oct_vol[(2U * 64U + 32U) * 64U + 32U];
    const float tumor_voxel = oct_vol[(18U * 64U + 32U) * 64U + 32U];
    const float floor_voxel = oct_vol[(52U * 64U + 32U) * 64U + 32U];
    assert(air_voxel < 0.10f);
    assert(tumor_voxel > 0.75f);
    assert(floor_voxel > 0.90f);

    // Verify Ultrasound 3D, Fluorescence 5-ALA, and IVUS volumes via slot rings
    for (uint8_t slot = 1; slot <= 3; ++slot) {
        SensorFrameHeader slot_hdr{};
        assert(ring.pop_slot_frame(slot, slot_hdr));
        assert(slot_hdr.slot_id == slot);
        assert(slot_hdr.zero_copy_data_ptr != nullptr);
        assert(slot_hdr.data_bytes == 64ULL * 64ULL * 64ULL * sizeof(float));
    }

    // Deterministic fault injection across pose, confidence, contact force, and ECG R-wave window
    track_twin->inject_motion_spike_um(120.0f, -90.0f, 0.0f); // 150 um norm
    track_twin->inject_confidence_dropout(0.42f);
    force_twin->inject_force_spike_n(4.75f);
    force_twin->inject_ecg_window_state(false);

    assert(ring.poll_and_fuse_tick() == 6U);
    const auto fault_snap = ring.get_fused_snapshot();
    assert(std::fabs(fault_snap.fused_displacement_norm_um - 150.0f) < 0.5f);
    assert(std::fabs(fault_snap.min_tracking_confidence - 0.42f) < 1e-4f);
    assert(std::fabs(fault_snap.peak_force_newtons - 4.75f) < 1e-4f);
    assert(!fault_snap.ecg_rwave_in_window);

    track_twin->clear_fault_injections();
    force_twin->clear_fault_injections();
    ring.poll_and_fuse_tick();
    assert(ring.get_fused_snapshot().ecg_rwave_in_window);
    ring.stop_all();
    std::cout << "         -> PASS\n";
}

void test_actuator_frame_packer_and_multiphy_fpga_bus() {
    std::cout << "[TEST 2] ActuatorFramePacker Even-Parity & Multi-PHY VirtualFPGABus Fault Latches...\n";

    Xy2GalvoActuatorDriver   xy2_drv;
    HifuSpiActuatorDriver    hifu_drv;
    RobotCanFdActuatorDriver robot_drv;
    PiezoDacActuatorDriver   piezo_drv;
    IreHvActuatorDriver      ire_drv;

    // 1. Verify bit packing & MSB [63] even parity across all 5 PHYs
    const auto sp_hifu = HifuSpiActuatorDriver::make_focal_setpoint(12.5f, -8.0f, 95.0f, true);
    const PackedActuatorFrame packed = hifu_drv.pack_setpoint(sp_hifu);
    assert(packed.phy_id() == ActuatorPhyId::HIFU_SPI);
    assert(packed.actuation_gate());
    assert(ActuatorFramePacker::verify_even_parity(packed.raw));
    for (int bit = 0; bit < 64; ++bit) {
        assert(!ActuatorFramePacker::verify_even_parity(packed.raw ^ (1ULL << bit)));
    }

    // 2. Route valid frames across PHYs 0..4 into VirtualFPGABus with hardware parity enabled
    VirtualFPGABus fpga(50);
    xy2_drv.configure_fpga_channel(fpga, true);
    hifu_drv.configure_fpga_channel(fpga, true);
    robot_drv.configure_fpga_channel(fpga, true);
    piezo_drv.configure_fpga_channel(fpga, true);
    ire_drv.configure_fpga_channel(fpga, true);

    assert(fpga.read_reg32(FPGARegisters::REG_MIN_SDF_UM) == 10000U);
    fpga.write_reg32(FPGARegisters::REG_SAFETY_FLOOR_UM, 500U);
    fpga.write_reg32(FPGARegisters::REG_MIN_SDF_UM, 1500U);

    assert(xy2_drv.push_to_fpga(fpga, Xy2GalvoActuatorDriver::make_optical_setpoint(1000.0f, -2000.0f, 20.0f, true)));
    assert(hifu_drv.push_to_fpga(fpga, sp_hifu));
    assert(robot_drv.push_to_fpga(fpga, RobotCanFdActuatorDriver::make_velocity_setpoint(5.0f, -2.5f, 1.0f, true)));
    assert(piezo_drv.push_to_fpga(fpga, PiezoDacActuatorDriver::make_stage_setpoint(120.0f, -80.0f, 45.0f, true)));
    assert(ire_drv.push_to_fpga(fpga, IreHvActuatorDriver::make_pulse_setpoint(0x000FU, 25U, 2800U, true)));

    assert(fpga.get_phy_frames_dispatched(0) == 1U);
    assert(fpga.get_phy_frames_dispatched(1) == 1U);
    assert(fpga.get_phy_frames_dispatched(2) == 1U);
    assert(fpga.get_phy_frames_dispatched(3) == 1U);
    assert(fpga.get_phy_frames_dispatched(4) == 1U);

    // 3. Test signed d_SDF safety floor breach (< 500 um) -> SDF_FLOOR_BREACH (8) & 1-clock delta
    fpga.write_reg32(FPGARegisters::REG_MIN_SDF_UM, static_cast<uint32_t>(-45));
    assert(!fpga.get_interlock_status().is_cleared);
    assert(fpga.get_interlock_status().active_fault == InterlockCause::SDF_FLOOR_BREACH);
    assert(fpga.read_reg32(FPGARegisters::REG_FAULT_CLK_DELTA) == 1U);

    // Recover
    fpga.write_reg32(FPGARegisters::REG_MIN_SDF_UM, 1800U);
    assert(fpga.reset_interlock());

    // 4. Test single-bit frame parity corruption -> FRAME_PARITY_ERROR (9), 0 frames added
    const uint32_t before_xy2 = fpga.get_phy_frames_dispatched(0);
    PackedActuatorFrame corrupted = xy2_drv.pack_setpoint(
        Xy2GalvoActuatorDriver::make_optical_setpoint(100.0f, 100.0f, 15.0f, true)
    );
    corrupted.raw ^= (1ULL << 19);
    fpga.write_reg32(FPGARegisters::REG_FIFO_PUSH_LO, corrupted.lo());
    fpga.write_reg32(FPGARegisters::REG_FIFO_PUSH_HI, corrupted.hi());
    assert(!fpga.get_interlock_status().is_cleared);
    assert(fpga.get_interlock_status().active_fault == InterlockCause::FRAME_PARITY_ERROR);
    assert(fpga.get_phy_frames_dispatched(0) == before_xy2);
    assert(fpga.reset_interlock());

    // 5. Test Cardiac ECG Out-of-Window HV Pulse Veto -> ECG_WINDOW_VETO (11), 0 HV pulses added
    const uint32_t before_ire = fpga.get_phy_frames_dispatched(4);
    fpga.set_ecg_rwave_window_ok(false);
    assert(!ire_drv.push_to_fpga(fpga, IreHvActuatorDriver::make_pulse_setpoint(0x0003U, 20U, 3000U, true)));
    assert(!fpga.get_interlock_status().is_cleared);
    assert(fpga.get_interlock_status().active_fault == InterlockCause::ECG_WINDOW_VETO);
    assert(fpga.get_phy_frames_dispatched(4) == before_ire);
    std::cout << "         -> PASS\n";
}

void test_onnx_container_guard() {
    std::cout << "[TEST 3] OnnxContainerGuard Bright-Line Silicon Lockout, SHA-256 & ECDSA P-256...\n";

    const std::string onnx_path = std::string(SURGICAL_CORE_TEST_ROOT_DIR) + "/models/micro_unet3d_64.onnx";
    const std::string real_sha256 = OnnxContainerGuard::compute_file_sha256_hex(onnx_path);
    assert(real_sha256.size() == 64U);

    // 1. Generate OpenSSL ECDSA P-256 technician keypair
    std::string priv_pem;
    std::string pub_pem;
    assert(OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(priv_pem, pub_pem));

    OnnxContainerManifest synth_manifest{};
    synth_manifest.onnx_path = onnx_path;
    synth_manifest.expected_sha256_hex = real_sha256;
    synth_manifest.is_synthetic_benchmark_only = true;
    synth_manifest.customer_signoff_id = "BENCH-HIL-2026";
    synth_manifest.technician_pubkey_pem = pub_pem;
    synth_manifest.technician_ecdsa_sig_hex =
        OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(real_sha256, synth_manifest.customer_signoff_id, priv_pem);

    // 2. Allowed in VIRTUAL_HIL
    std::string reason;
    assert(OnnxContainerGuard::validate_for_arming(synth_manifest, ExecutionTargetMode::VIRTUAL_HIL, reason));
    assert(reason == "OK");

    // 3. BRIGHT-LINE VETO in PHYSICAL_SILICON even when SHA-256 and ECDSA signature are 100% valid!
    assert(!OnnxContainerGuard::validate_for_arming(synth_manifest, ExecutionTargetMode::PHYSICAL_SILICON, reason));
    assert(reason == "BRIGHT_LINE_VETO: Synthetic benchmark ONNX model cannot arm PHYSICAL_SILICON");

    // 4. Customer-trained production model (is_synthetic_benchmark_only = false) signed by technician arms PHYSICAL_SILICON
    OnnxContainerManifest prod_manifest = synth_manifest;
    prod_manifest.is_synthetic_benchmark_only = false;
    prod_manifest.customer_signoff_id = "CUST-MAYO-CLINICAL-SIGNOFF-001";
    prod_manifest.technician_ecdsa_sig_hex =
        OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(real_sha256, prod_manifest.customer_signoff_id, priv_pem);
    assert(OnnxContainerGuard::validate_for_arming(prod_manifest, ExecutionTargetMode::PHYSICAL_SILICON, reason));

    // 5. Tampered customer_signoff_id rejects ECDSA verification
    OnnxContainerManifest forged_signoff = prod_manifest;
    forged_signoff.customer_signoff_id = "CUST-FORGED-ID";
    assert(!OnnxContainerGuard::validate_for_arming(forged_signoff, ExecutionTargetMode::PHYSICAL_SILICON, reason));

    // 6. On-disk binary tampering (1 byte altered) rejects SHA-256 verification
    const auto tmp_path = std::filesystem::temp_directory_path() / "sc_tampered_model_test.onnx";
    {
        std::ifstream src(onnx_path, std::ios::binary);
        std::string bytes((std::istreambuf_iterator<char>(src)), std::istreambuf_iterator<char>());
        assert(!bytes.empty());
        bytes[bytes.size() / 2] = static_cast<char>(bytes[bytes.size() / 2] ^ 0x5AU);
        std::ofstream dst(tmp_path, std::ios::binary);
        dst.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    }
    OnnxContainerManifest tampered_disk = prod_manifest;
    tampered_disk.onnx_path = tmp_path.string();
    assert(!OnnxContainerGuard::validate_for_arming(tampered_disk, ExecutionTargetMode::PHYSICAL_SILICON, reason));
    std::error_code ec;
    std::filesystem::remove(tmp_path, ec);

    // 7. Missing file rejects
    OnnxContainerManifest missing = prod_manifest;
    missing.onnx_path = "/nonexistent/surgical_core/missing.onnx";
    assert(!OnnxContainerGuard::validate_for_arming(missing, ExecutionTargetMode::VIRTUAL_HIL, reason));
    std::cout << "         -> PASS\n";
}

void test_blackbox_524b_recorder() {
    std::cout << "[TEST 4] Zero-PHI 64-Byte BlackBox524BRecorder, Hash Chain & ECDSA Certificate...\n";

    static_assert(sizeof(BlackBox524BFrame) == 64, "Exact 64-byte Zero-PHI frame required");
    static_assert(std::is_trivially_copyable_v<BlackBox524BFrame>, "Trivially copyable frame required");

    BlackBox524BRecorder recorder;
    VirtualFPGABus fpga(50);
    fpga.write_reg32(FPGARegisters::REG_SAFETY_FLOOR_UM, 500U);
    fpga.write_reg32(FPGARegisters::REG_MIN_SDF_UM, 1200U);

    // Stream 5,000 frames (> 4,096 ring capacity) to exercise lock-free circular wraparound
    for (uint64_t i = 0; i < 5000ULL; ++i) {
        recorder.record_from_fpga(
            fpga,
            1'000'000ULL + i * 50'000ULL,
            i * 5000ULL,
            static_cast<int16_t>(i & 0x7FFFU),
            static_cast<int16_t>(-(static_cast<int16_t>(i & 0x3FFFU))),
            120U,
            static_cast<uint8_t>(ActuatorPhyId::HIFU_SPI),
            1U,
            42U
        );
    }
    assert(recorder.total_frames_recorded() == 5000ULL);
    assert(recorder.current_window_size() == BlackBox524BRecorder::kRingCapacity);

    // Trigger hardware SDF breach & record fault frame
    fpga.write_reg32(FPGARegisters::REG_MIN_SDF_UM, 280U); // < 500 um floor -> trips SDF_FLOOR_BREACH
    recorder.record_from_fpga(fpga, 300'000'000ULL, 25'000'001ULL, 0, 0, 0, 1U, 0U, 38U);

    const auto entry0 = recorder.freeze_fault_window("ISO14971-HAZ-SDF-FLOOR-008");
    assert(entry0.entry_index == 0U);
    assert(entry0.window_frames.size() == BlackBox524BRecorder::kRingCapacity);
    assert(entry0.latched_interlock_cause == static_cast<uint32_t>(InterlockCause::SDF_FLOOR_BREACH));
    assert(entry0.max_fault_clk_delta == 1U);
    assert(entry0.min_observed_sdf_um == 280);
    assert(entry0.chain_hash_sha256.size() == 64U);
    assert(BlackBox524BRecorder::verify_ecdsa_p256_hex(
        entry0.chain_hash_sha256, entry0.ecdsa_p256_sig_hex, recorder.device_public_key_pem()));

    // Second chained hazard freeze (ECG veto)
    fpga.write_reg32(FPGARegisters::REG_MIN_SDF_UM, 1500U);
    assert(fpga.reset_interlock());
    fpga.trip_interlock(InterlockCause::ECG_WINDOW_VETO);
    recorder.record_from_fpga(fpga, 310'000'000ULL, 25'500'000ULL, 0, 0, 0, 4U, 0U, 35U);

    const auto entry1 = recorder.freeze_fault_window("ISO14971-HAZ-IRE-ECG-011");
    assert(entry1.entry_index == 1U);
    assert(entry1.prev_chain_hash_sha256 == entry0.chain_hash_sha256);
    assert(recorder.verify_ledger_integrity());

    // Emit & cryptographically verify V&V compliance JSON certificate
    const std::string cert_json = recorder.synthesize_vv_certificate_json();
    assert(cert_json.find("SurgicalCore.OS.v1.0.VVComplianceCertificate") != std::string::npos);
    assert(cert_json.find("\"ledger_integrity_verified\":true") != std::string::npos);
    assert(cert_json.find("\"frame_size_bytes\":64") != std::string::npos);
    assert(cert_json.find("\"contains_phi\":false") != std::string::npos);

    auto extract_hex_field = [&cert_json](const std::string& key) -> std::string {
        const std::string pat = "\"" + key + "\": \"";
        const size_t pos = cert_json.find(pat);
        assert(pos != std::string::npos);
        const size_t start = pos + pat.size();
        const size_t end = cert_json.find('"', start);
        assert(end != std::string::npos);
        return cert_json.substr(start, end - start);
    };
    const std::string cert_sha = extract_hex_field("certificate_body_sha256");
    const std::string cert_sig = extract_hex_field("certificate_ecdsa_p256_sig_hex");
    assert(BlackBox524BRecorder::verify_ecdsa_p256_hex(
        cert_sha, cert_sig, recorder.device_public_key_pem()));

#ifdef SURGICAL_CORE_TEST_HOOKS
    // Simulate post-hoc forensic tampering of frozen frame -> ledger verification MUST fail
    assert(recorder.tamper_ledger_entry_for_audit_test(0, 9999));
    assert(!recorder.verify_ledger_integrity());
    const std::string tampered_cert = recorder.synthesize_vv_certificate_json();
    assert(tampered_cert.find("\"ledger_integrity_verified\":false") != std::string::npos);
#endif
    std::cout << "         -> PASS\n";
}

} // namespace

int main() {
    std::cout << "=== SurgicalCore OS v1.0 Multi-Modal HAL, ONNX Bright-Line & 524B Black-Box Suite ===\n";
    test_multimodal_sensor_twins_and_ring();
    test_actuator_frame_packer_and_multiphy_fpga_bus();
    test_onnx_container_guard();
    test_blackbox_524b_recorder();
    std::cout << "[ALL MULTIMODAL HAL & FDA 524B TESTS PASSED]\n";
    return 0;
}
