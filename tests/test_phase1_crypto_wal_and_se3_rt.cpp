#include "actuator_driver_interface.hpp"
#include "biomechanical_deformation_solver.hpp"
#include "blackbox_524b_recorder.hpp"
#include "f_theta_compensator.hpp"
#include "multimodal_sensor_twins.hpp"
#include "onnx_container_guard.hpp"
#include "onnx_inference_engine.hpp"
#include "procedure_profile_runner.hpp"
#include "realtime_thread_guard.hpp"
#include "spatial_registration_engine.hpp"
#include "svo_volume.hpp"
#include "virtual_fpga_bus.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <string>
#include <vector>

#ifndef SURGICAL_CORE_TEST_ROOT_DIR
#define SURGICAL_CORE_TEST_ROOT_DIR "."
#endif

#define SC_P1_REQUIRE(cond)                                                                        \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::cerr << "[PHASE 1B TEST FAILED] " #cond " at " << __FILE__ << ":" << __LINE__     \
                      << "\n";                                                                     \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

namespace {

using namespace SurgicalCore;

std::string resolve_micro_unet_path() {
    const std::vector<std::string> candidates = {
        std::string(SURGICAL_CORE_TEST_ROOT_DIR) + "/models/micro_unet3d_64.onnx",
        "models/micro_unet3d_64.onnx",
        "../models/micro_unet3d_64.onnx",
        "../../models/micro_unet3d_64.onnx"
    };
    for (const auto& c : candidates) {
        std::error_code ec;
        if (std::filesystem::exists(c, ec)) {
            return std::filesystem::canonical(c, ec).string();
        }
    }
    return candidates.front();
}

// ---------------------------------------------------------------------------
// Test (a): OnnxContainerGuard Root-CA Pinning, Empty-Sig Lockout & Zero-TOCTOU
// ---------------------------------------------------------------------------
void test_onnx_root_ca_and_zero_toctou_buffer_loading() {
    std::cout << "[TEST 1] OnnxContainerGuard Root-CA X.509 Pinning, Empty-Sig Lockout & Zero-TOCTOU...\n";

    AI::OnnxContainerGuard::clear_trusted_authorities();

    const std::string onnx_path = resolve_micro_unet_path();
    const std::string sha256 = AI::OnnxContainerGuard::compute_file_sha256_hex(onnx_path);
    SC_P1_REQUIRE(sha256.size() == 64U);

    // 1. Unsigned production manifest MUST unconditionally fail in PHYSICAL_SILICON (closes empty-sig bypass)
    AI::OnnxContainerManifest unsigned_manifest{};
    unsigned_manifest.onnx_path = onnx_path;
    unsigned_manifest.expected_sha256_hex = sha256;
    unsigned_manifest.is_synthetic_benchmark_only = false;
    unsigned_manifest.customer_signoff_id = "CUST-SILICON-UNSIGNED-ATTEMPT";
    // Both technician_pubkey_pem and technician_ecdsa_sig_hex intentionally empty!

    std::string reason;
    SC_P1_REQUIRE(!AI::OnnxContainerGuard::validate_for_arming(
        unsigned_manifest, AI::ExecutionTargetMode::PHYSICAL_SILICON, reason));
    SC_P1_REQUIRE(reason.find("ECDSA_SIGNATURE_REQUIRED") != std::string::npos);

    // Partial signature fields also fail
    AI::OnnxContainerManifest half_signed = unsigned_manifest;
    std::string rogue_priv, rogue_pub;
    SC_P1_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(rogue_priv, rogue_pub));
    half_signed.technician_pubkey_pem = rogue_pub;
    SC_P1_REQUIRE(!AI::OnnxContainerGuard::validate_for_arming(
        half_signed, AI::ExecutionTargetMode::PHYSICAL_SILICON, reason));

    // 2. Establish Trusted Root-CA Keypair & Self-Signed X.509v3 CA Certificate
    std::string root_ca_priv, root_ca_pub, root_ca_cert_pem;
    SC_P1_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(root_ca_priv, root_ca_pub));
    SC_P1_REQUIRE(AI::OnnxContainerGuard::issue_x509_cert_p256_pem(
        "SurgicalCore Production Root CA",
        root_ca_pub,
        "SurgicalCore Production Root CA",
        root_ca_priv,
        /*is_ca=*/true,
        root_ca_cert_pem));

    SC_P1_REQUIRE(AI::OnnxContainerGuard::enroll_trusted_signer_pubkey_pem(root_ca_cert_pem));
    AI::OnnxContainerGuard::set_require_pinned_authority(true);
    SC_P1_REQUIRE(AI::OnnxContainerGuard::trusted_authority_count() == 1U);

    // 3. Wrong-CA / Self-Asserted Signer MUST be hard-rejected even with valid SHA-256 & ECDSA signature
    std::string wrong_ca_priv, wrong_ca_pub, rogue_cert_pem;
    SC_P1_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(wrong_ca_priv, wrong_ca_pub));
    SC_P1_REQUIRE(AI::OnnxContainerGuard::issue_x509_cert_p256_pem(
        "Rogue Technician Signer",
        rogue_pub,
        "Untrusted Rogue Root CA",
        wrong_ca_priv,
        /*is_ca=*/false,
        rogue_cert_pem));

    AI::OnnxContainerManifest rogue_manifest{};
    rogue_manifest.onnx_path = onnx_path;
    rogue_manifest.expected_sha256_hex = sha256;
    rogue_manifest.is_synthetic_benchmark_only = false;
    rogue_manifest.customer_signoff_id = "CUST-ROGUE-CA-001";
    rogue_manifest.technician_pubkey_pem = rogue_pub;
    rogue_manifest.technician_cert_pem = rogue_cert_pem;
    rogue_manifest.technician_ecdsa_sig_hex = AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
        sha256, rogue_manifest.customer_signoff_id, rogue_priv);

    SC_P1_REQUIRE(!AI::OnnxContainerGuard::validate_for_arming(
        rogue_manifest, AI::ExecutionTargetMode::PHYSICAL_SILICON, reason));
    SC_P1_REQUIRE(reason.find("UNTRUSTED_SIGNER_AUTHORITY") != std::string::npos);

    // Self-asserted pubkey without CA cert is also rejected under Root-CA pinning
    AI::OnnxContainerManifest self_asserted = rogue_manifest;
    self_asserted.technician_cert_pem.clear();
    SC_P1_REQUIRE(!AI::OnnxContainerGuard::validate_for_arming(
        self_asserted, AI::ExecutionTargetMode::PHYSICAL_SILICON, reason));
    SC_P1_REQUIRE(reason.find("UNTRUSTED_SIGNER_AUTHORITY") != std::string::npos);

    // 4. Legitimate Technician Leaf Certificate Issued by Enrolled Root-CA Passes X509_verify & Loads Zero-TOCTOU
    std::string tech_priv, tech_pub, tech_cert_pem;
    SC_P1_REQUIRE(AI::OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(tech_priv, tech_pub));
    SC_P1_REQUIRE(AI::OnnxContainerGuard::issue_x509_cert_p256_pem(
        "Authorized Clinical Field Engineer #42",
        tech_pub,
        "SurgicalCore Production Root CA",
        root_ca_priv,
        /*is_ca=*/false,
        tech_cert_pem));

    std::string extracted_leaf_pub;
    SC_P1_REQUIRE(AI::OnnxContainerGuard::verify_x509_cert_signed_by_authority(
        tech_cert_pem, root_ca_cert_pem, &extracted_leaf_pub));
    SC_P1_REQUIRE(!extracted_leaf_pub.empty());

    // Copy ONNX to a temporary path, validate_and_load_for_arming, then DELETE the file on disk BEFORE
    // initializing Ort::Session — proving Ort::Session loads strictly from verified_model_bytes (0 TOCTOU)!
    const auto temp_onnx = std::filesystem::temp_directory_path() / "sc_phase1_toctou_verified.onnx";
    std::filesystem::copy_file(onnx_path, temp_onnx, std::filesystem::copy_options::overwrite_existing);

    AI::OnnxContainerManifest valid_manifest{};
    valid_manifest.onnx_path = temp_onnx.string();
    valid_manifest.expected_sha256_hex = sha256;
    valid_manifest.is_synthetic_benchmark_only = false;
    valid_manifest.customer_signoff_id = "CUST-MAYO-SILICON-PROD-2026";
    valid_manifest.technician_pubkey_pem = tech_pub;
    valid_manifest.technician_cert_pem = tech_cert_pem;
    valid_manifest.technician_ecdsa_sig_hex = AI::OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(
        sha256, valid_manifest.customer_signoff_id, tech_priv);

    const auto arm_res = AI::OnnxContainerGuard::validate_and_load_for_arming(
        valid_manifest, AI::ExecutionTargetMode::PHYSICAL_SILICON);
    SC_P1_REQUIRE(arm_res.allowed);
    SC_P1_REQUIRE(arm_res.reason == "OK");
    SC_P1_REQUIRE(arm_res.computed_sha256_hex == sha256);
    SC_P1_REQUIRE(arm_res.verified_model_bytes != nullptr && !arm_res.verified_model_bytes->empty());

    // Delete file from disk before initializing ONNX engine to prove zero disk re-open!
    std::error_code ec;
    std::filesystem::remove(temp_onnx, ec);
    SC_P1_REQUIRE(!std::filesystem::exists(temp_onnx, ec));

    AI::ModelConfig strict_cfg{};
    strict_cfg.backend = AI::BackendType::ONNX_RUNTIME;
    strict_cfg.model_file_path = temp_onnx.string(); // Deleted path!
    strict_cfg.allow_heuristic_fallback = false;

    AI::ONNXInferenceEngine engine(strict_cfg);
    // Initial path-based configure fails closed because temp_onnx was deleted and fallback is false
    SC_P1_REQUIRE(!engine.is_model_loaded() && !engine.is_hardware_accelerated());

    // Initialize zero-copy from verified in-memory bytes -> MUST succeed and run real 5D neural weights!
    SC_P1_REQUIRE(engine.initialize_from_verified_buffer(
        arm_res.verified_model_bytes->data(), arm_res.verified_model_bytes->size()));
    SC_P1_REQUIRE(engine.is_model_loaded());
    SC_P1_REQUIRE(engine.is_hardware_accelerated());

    Reconstruction::SVOVolume vol(64, 64, 64);
    for (uint32_t z = 16; z < 32; ++z) {
        for (uint32_t y = 20; y < 44; ++y) {
            for (uint32_t x = 20; x < 44; ++x) {
                vol.set_voxel(x, y, z, 75.0f);
            }
        }
    }
    AI::VoxelProbabilityMap prob_map;
    SC_P1_REQUIRE(engine.segment_volume(vol, prob_map));

    // Corrupt buffer with allow_heuristic_fallback == false MUST refuse session init and inference
    const std::array<uint8_t, 16> corrupt_bytes{0xDE, 0xAD, 0xBE, 0xEF};
    SC_P1_REQUIRE(!engine.initialize_from_verified_buffer(corrupt_bytes.data(), corrupt_bytes.size()));
    SC_P1_REQUIRE(!engine.is_model_loaded() && !engine.is_hardware_accelerated());
    SC_P1_REQUIRE(!engine.segment_volume(vol, prob_map));

    AI::OnnxContainerGuard::clear_trusted_authorities();
    std::cout << "         -> PASS\n";
}

// ---------------------------------------------------------------------------
// Test (b): BlackBox524BRecorder AES-256-GCM Sealed Key & Crash-Safe NVMe WAL
// ---------------------------------------------------------------------------
void test_blackbox_wal_persistence_and_sealed_identity_key() {
    std::cout << "[TEST 2] BlackBox524BRecorder AES-256-GCM Key Sealing, Persistent WAL & 1-Bit Tamper...\n";

    const auto tmp_dir = std::filesystem::temp_directory_path();
    const auto key_path = tmp_dir / "sc_phase1_device_identity.sealed";
    const auto wal_path = tmp_dir / "sc_phase1_blackbox_524b.wal";
    std::error_code ec;
    std::filesystem::remove(key_path, ec);
    std::filesystem::remove(wal_path, ec);

    std::array<uint8_t, 32> hardware_kek{};
    for (size_t i = 0; i < hardware_kek.size(); ++i) {
        hardware_kek[i] = static_cast<uint8_t>(0xA5U ^ static_cast<uint8_t>(i * 7U + 3U));
    }

    std::string original_pubkey_pem;
    std::string ckpt0_hash;
    std::string ckpt1_hash;

    // Boot Cycle #1: Seal ECDSA P-256 identity key, record 320 frames + 2 hash-chained fault checkpoints, then destroy
    {
        Safety::BlackBox524BRecorder rec1;
        SC_P1_REQUIRE(rec1.load_or_seal_identity_key(key_path.string(), hardware_kek));
        original_pubkey_pem = rec1.device_public_key_pem();
        SC_P1_REQUIRE(!original_pubkey_pem.empty());

        SC_P1_REQUIRE(rec1.enable_persistent_wal(wal_path.string(), /*fsync_on_fault=*/true));
        SC_P1_REQUIRE(rec1.is_persistent_wal_enabled());

        HAL::VirtualFPGABus fpga(100);
        fpga.write_reg32(HAL::FPGARegisters::REG_SAFETY_FLOOR_UM, 500U);
        fpga.write_reg32(HAL::FPGARegisters::REG_MIN_SDF_UM, 1400U);

        for (uint64_t i = 0; i < 320ULL; ++i) {
            rec1.record_from_fpga(
                fpga,
                10'000'000ULL + i * 50'000ULL,
                i * 5000ULL,
                static_cast<int16_t>(100 + static_cast<int16_t>(i)),
                static_cast<int16_t>(-50 - static_cast<int16_t>(i)),
                15U,
                static_cast<uint8_t>(HAL::ActuatorPhyId::XY2_100),
                1U,
                38U);
        }

        // Verify per-slot sequence lock consistent read
        Safety::BlackBox524BFrame slot_sample{};
        SC_P1_REQUIRE(rec1.try_read_slot_consistent(319U, slot_sample));
        SC_P1_REQUIRE(Safety::BlackBox524BRecorder::verify_frame_crc32(slot_sample));
        SC_P1_REQUIRE(slot_sample.ch_a == static_cast<int16_t>(100 + 319));

        // Fault #1: SDF floor breach -> immediate fsync on fault frame & checkpoint
        fpga.write_reg32(HAL::FPGARegisters::REG_MIN_SDF_UM, 240U);
        rec1.record_from_fpga(fpga, 50'000'000ULL, 1'605'000ULL, 0, 0, 0U, 0U, 0U, 25U);
        const auto e0 = rec1.freeze_fault_window("ISO-14971-WAL-TEST-SDF-001");
        ckpt0_hash = e0.chain_hash_sha256;
        SC_P1_REQUIRE(ckpt0_hash.size() == 64U);

        // Fault #2: Motion watchdog breach -> chained onto ckpt0_hash
        fpga.write_reg32(HAL::FPGARegisters::REG_MIN_SDF_UM, 1400U);
        SC_P1_REQUIRE(fpga.reset_interlock());
        fpga.trip_interlock(HAL::InterlockCause::MOTION_WATCHDOG);
        rec1.record_from_fpga(fpga, 60'000'000ULL, 1'700'000ULL, 0, 0, 0U, 0U, 0U, 22U);
        const auto e1 = rec1.freeze_fault_window("ISO-14971-WAL-TEST-MOT-002");
        ckpt1_hash = e1.chain_hash_sha256;
        SC_P1_REQUIRE(e1.prev_chain_hash_sha256 == ckpt0_hash);
        SC_P1_REQUIRE(rec1.verify_ledger_integrity());
    }

    // Wrong KEK MUST fail AES-256-GCM unsealing
    {
        Safety::BlackBox524BRecorder wrong_kek_rec;
        auto bad_kek = hardware_kek;
        bad_kek[0] ^= 0x01U;
        SC_P1_REQUIRE(!wrong_kek_rec.load_or_seal_identity_key(key_path.string(), bad_kek));
    }

    // Boot Cycle #2: Reconstruct fresh recorder, unseal persistent ECDSA key, recover WAL & continue hash chain!
    {
        Safety::BlackBox524BRecorder rec2;
        SC_P1_REQUIRE(rec2.load_or_seal_identity_key(key_path.string(), hardware_kek));
        SC_P1_REQUIRE(rec2.device_public_key_pem() == original_pubkey_pem);

        Safety::WalRecoveryReport wal_rep{};
        SC_P1_REQUIRE(Safety::BlackBox524BRecorder::recover_and_verify_wal(
            wal_path.string(), wal_rep, original_pubkey_pem));
        SC_P1_REQUIRE(wal_rep.valid);
        SC_P1_REQUIRE(wal_rep.recovered_frames == 322ULL);
        SC_P1_REQUIRE(wal_rep.recovered_checkpoints == 2ULL);
        SC_P1_REQUIRE(wal_rep.tip_chain_hash_sha256 == ckpt1_hash);

        SC_P1_REQUIRE(rec2.recover_from_wal(wal_path.string(), /*continue_appending=*/true));
        SC_P1_REQUIRE(rec2.total_frames_recorded() == 322ULL);
        SC_P1_REQUIRE(rec2.verify_ledger_integrity());

        // Append post-reboot frame & checkpoint #3 -> must chain seamlessly onto ckpt1_hash!
        Safety::BlackBox524BFrame f3{};
        f3.monotonic_ns = 75'000'000ULL;
        f3.bar0_interlock_cause = static_cast<uint32_t>(HAL::InterlockCause::E_STOP_BUTTON);
        f3.min_sdf_um = 950;
        f3.fault_clk_delta = 1U;
        rec2.record_frame(f3);

        const auto e2 = rec2.freeze_fault_window("ISO-14971-WAL-POST-REBOOT-003");
        SC_P1_REQUIRE(e2.entry_index == 2U);
        SC_P1_REQUIRE(e2.prev_chain_hash_sha256 == ckpt1_hash);
        SC_P1_REQUIRE(rec2.verify_ledger_integrity());
    }

    // Corrupt 1 single bit on disk in WAL journal -> recover_and_verify_wal MUST detect & reject!
    {
        std::fstream wal_io(wal_path, std::ios::in | std::ios::out | std::ios::binary);
        SC_P1_REQUIRE(wal_io.is_open());
        wal_io.seekg(0, std::ios::end);
        const auto sz = wal_io.tellg();
        SC_P1_REQUIRE(sz > 128);
        const auto flip_pos = sz / 2;
        wal_io.seekg(flip_pos);
        char byte_val = 0;
        wal_io.read(&byte_val, 1);
        byte_val = static_cast<char>(byte_val ^ 0x01); // 1-bit disk corruption
        wal_io.seekp(flip_pos);
        wal_io.write(&byte_val, 1);
        wal_io.close();

        Safety::WalRecoveryReport bad_rep{};
        SC_P1_REQUIRE(!Safety::BlackBox524BRecorder::recover_and_verify_wal(
            wal_path.string(), bad_rep, original_pubkey_pem));
        SC_P1_REQUIRE(!bad_rep.valid);
    }

    // Corrupt 1 single bit in sealed key file -> AES-256-GCM authentication MUST reject!
    {
        std::fstream key_io(key_path, std::ios::in | std::ios::out | std::ios::binary);
        SC_P1_REQUIRE(key_io.is_open());
        key_io.seekg(-4, std::ios::end);
        const auto pos = key_io.tellg();
        char b = 0;
        key_io.read(&b, 1);
        b = static_cast<char>(b ^ 0x01);
        key_io.seekp(pos);
        key_io.write(&b, 1);
        key_io.close();

        Safety::BlackBox524BRecorder rec_tampered;
        SC_P1_REQUIRE(!rec_tampered.load_or_seal_identity_key(key_path.string(), hardware_kek));
    }

    std::filesystem::remove(key_path, ec);
    std::filesystem::remove(wal_path, ec);
    std::cout << "         -> PASS\n";
}

// ---------------------------------------------------------------------------
// Test (c): RealtimeThreadGuard 1 kHz / 20 kHz Pacing & Zero-Heap Registration
// ---------------------------------------------------------------------------
void test_realtime_thread_guard_and_zero_heap_registration() {
    std::cout << "[TEST 3] RealtimeThreadGuard (1 kHz & 20 kHz) & Zero-Heap Registration Determinism...\n";

    // 1. 1 kHz periodic loop (1,000,000 ns period, 20 cycles = ~20 ms)
    Safety::RealtimeThreadConfig rt_cfg{};
    rt_cfg.period_ns = 1'000'000ULL;
    rt_cfg.fifo_priority = 80;
    rt_cfg.lock_memory_pages = true;

    Safety::RealtimeThreadGuard guard(rt_cfg);
    const auto cap = guard.activate();
    (void)cap; // Graceful capability reporting on unprivileged CI runners

    const uint64_t t0_1khz = Safety::RealtimeThreadGuard::monotonic_now_ns();
    for (int i = 0; i < 20; ++i) {
        (void)guard.wait_next_period();
    }
    const uint64_t dt_1khz_ns = Safety::RealtimeThreadGuard::monotonic_now_ns() - t0_1khz;
    const auto stats_1khz = guard.get_jitter_stats();
    SC_P1_REQUIRE(stats_1khz.cycles_executed == 20ULL);
    SC_P1_REQUIRE(dt_1khz_ns >= 18'000'000ULL); // At least 18 ms elapsed for 20 x 1 ms deadlines
    SC_P1_REQUIRE(stats_1khz.min_jitter_ns <= stats_1khz.p99_jitter_ns);
    SC_P1_REQUIRE(stats_1khz.p99_jitter_ns <= stats_1khz.max_jitter_ns);

    // 2. 20 kHz periodic loop (50,000 ns = 50 us period, 100 cycles = ~5 ms)
    guard.reset_period(50'000ULL);
    const uint64_t t0_20khz = Safety::RealtimeThreadGuard::monotonic_now_ns();
    for (int i = 0; i < 100; ++i) {
        (void)guard.wait_next_period();
    }
    const uint64_t dt_20khz_ns = Safety::RealtimeThreadGuard::monotonic_now_ns() - t0_20khz;
    const auto stats_20khz = guard.get_jitter_stats();
    SC_P1_REQUIRE(stats_20khz.cycles_executed == 100ULL);
    SC_P1_REQUIRE(dt_20khz_ns >= 4'000'000ULL);

    const auto& hist = guard.jitter_histogram_us();
    const uint32_t total_bucketed = std::accumulate(hist.begin(), hist.end(), 0U);
    SC_P1_REQUIRE(total_bucketed == 100U);

    std::cout << "         -> 20 kHz pacer jitter (ns): min=" << stats_20khz.min_jitter_ns
              << " mean=" << std::fixed << std::setprecision(0) << stats_20khz.mean_jitter_ns
              << " p99=" << stats_20khz.p99_jitter_ns
              << " max=" << stats_20khz.max_jitter_ns << "\n";

    // 3. Zero-heap BiomechanicalDeformationSolver buffer reuse verification
    Registration::BiomechanicalDeformationSolver deform;
    const size_t initial_cap = deform.scratch_buffer_capacity();
    SC_P1_REQUIRE(initial_cap >= 64U * 67U);

    const std::vector<Registration::Point3D> ref_pts = {
        {-10.0f, -10.0f, 150.0f},
        { 10.0f, -10.0f, 150.0f},
        { 10.0f,  10.0f, 150.0f},
        {-10.0f,  10.0f, 150.0f},
        {  0.0f,   0.0f, 150.0f}
    };
    auto live_pts = ref_pts;
    for (int iter = 0; iter < 100; ++iter) {
        live_pts[4].z = 150.0f + 0.002f * static_cast<float>(iter);
        SC_P1_REQUIRE(deform.compute_deformation_field(ref_pts, live_pts));
        SC_P1_REQUIRE(deform.scratch_buffer_capacity() == initial_cap);
    }

    // 4. SpatialRegistrationEngine production mode: no synthetic respiration & no +8.5 um offset
    Registration::SpatialRegistrationEngine reg;
    SC_P1_REQUIRE(!reg.is_synthetic_respiration_enabled());
    reg.register_oct_volume(Registration::Matrix4x4f::translation(0.0f, 0.0f, 150.0f));

    HAL::StereoFrameView stationary_frame{};
    stationary_frame.frame_index = 1;
    stationary_frame.timestamp_ns = 1'250'000'000ULL; // Peak of 0.20 Hz sine wave if synthetic wave were active!
    SC_P1_REQUIRE(reg.update_tracking_frame(stationary_frame));
    SC_P1_REQUIRE(reg.get_telemetry().tracking_error_um < 0.05f);

    const auto mapped_prod = reg.map_margin_point_to_galvo({0.0f, 0.0f, 0.0f});
    SC_P1_REQUIRE(std::abs(mapped_prod.z - 150.0f) < 1e-4f); // Zero unrequested respiratory Z drift in production!

    // Explicit simulation opt-in enables respiratory wave
    reg.set_synthetic_respiration_enabled(true);
    SC_P1_REQUIRE(reg.update_tracking_frame(stationary_frame));
    const auto mapped_sim = reg.map_margin_point_to_galvo({0.0f, 0.0f, 0.0f});
    SC_P1_REQUIRE(std::abs((mapped_sim.z - 150.0f) - 0.040f) < 0.015f);

    std::cout << "         -> PASS\n";
}

// ---------------------------------------------------------------------------
// Test (d): Closed-Loop SE(3) Kinematics Shift in ProcedureProfileRunner
// ---------------------------------------------------------------------------
class PoseControlledSensorWrapper final : public HAL::ISensorDriver {
public:
    explicit PoseControlledSensorWrapper(std::shared_ptr<HAL::ISensorDriver> inner)
        : inner_(std::move(inner)) {}

    [[nodiscard]] std::string driver_name() const override { return inner_->driver_name(); }
    [[nodiscard]] HAL::SensorModality modality() const noexcept override { return inner_->modality(); }
    [[nodiscard]] uint32_t nominal_rate_hz() const noexcept override { return inner_->nominal_rate_hz(); }
    [[nodiscard]] bool is_volumetric() const noexcept override { return inner_->is_volumetric(); }

    bool start() override { return inner_->start(); }
    void stop() override { inner_->stop(); }
    [[nodiscard]] bool is_running() const noexcept override { return inner_->is_running(); }

    void set_sensor_to_world_translation_mm(float tx_mm, float ty_mm, float tz_mm) noexcept {
        tx_mm_ = tx_mm;
        ty_mm_ = ty_mm;
        tz_mm_ = tz_mm;
    }

    bool poll_next_frame(HAL::SensorFrameHeader& out_frame) override {
        if (!inner_->poll_next_frame(out_frame)) {
            return false;
        }
        out_frame.T_sensor_to_world[0]  = 1.0f; out_frame.T_sensor_to_world[1]  = 0.0f;
        out_frame.T_sensor_to_world[2]  = 0.0f; out_frame.T_sensor_to_world[3]  = tx_mm_;
        out_frame.T_sensor_to_world[4]  = 0.0f; out_frame.T_sensor_to_world[5]  = 1.0f;
        out_frame.T_sensor_to_world[6]  = 0.0f; out_frame.T_sensor_to_world[7]  = ty_mm_;
        out_frame.T_sensor_to_world[8]  = 0.0f; out_frame.T_sensor_to_world[9]  = 0.0f;
        out_frame.T_sensor_to_world[10] = 1.0f; out_frame.T_sensor_to_world[11] = tz_mm_;
        out_frame.T_sensor_to_world[12] = 0.0f; out_frame.T_sensor_to_world[13] = 0.0f;
        out_frame.T_sensor_to_world[14] = 0.0f; out_frame.T_sensor_to_world[15] = 1.0f;
        return true;
    }

private:
    std::shared_ptr<HAL::ISensorDriver> inner_;
    float tx_mm_{0.0f};
    float ty_mm_{0.0f};
    float tz_mm_{0.0f};
};

void test_procedure_profile_runner_se3_closed_loop_shift() {
    std::cout << "[TEST 4] ProcedureProfileRunner True 3D SE(3) Closed-Loop Kinematics (+1.5 mm, -0.8 mm, 0.0 mm)...\n";

    Benchmark::ProcedureProfileRunner runner;
    std::string err;
    SC_P1_REQUIRE(runner.load_canonical_profile("oct_laser_microablation", err));
    SC_P1_REQUIRE(runner.configure_and_arm(err));

    auto oct_twin = std::make_shared<HAL::OctVolumetricSensorTwin>();
    SC_P1_REQUIRE(oct_twin->start());
    auto steerable_oct = std::make_shared<PoseControlledSensorWrapper>(oct_twin);
    SC_P1_REQUIRE(runner.replace_sensor_slot_driver(0U, steerable_oct));

    // Baseline closed-loop tick at Identity T_sensor_to_world
    steerable_oct->set_sensor_to_world_translation_mm(0.0f, 0.0f, 0.0f);
    double loop_ms_0 = 0.0;
    SC_P1_REQUIRE(runner.step_closed_loop_tick(&loop_ms_0));
    const auto kin_0 = runner.last_kinematics_telemetry();
    SC_P1_REQUIRE(HAL::ActuatorFramePacker::verify_even_parity(kin_0.last_packed_frame.raw));
    SC_P1_REQUIRE(kin_0.last_packed_frame.actuation_gate());

    // Shift SensorFrameHeader::T_sensor_to_world[16] translation by (+1.5 mm, -0.8 mm, 0.0 mm)
    steerable_oct->set_sensor_to_world_translation_mm(+1.5f, -0.8f, 0.0f);
    double loop_ms_1 = 0.0;
    SC_P1_REQUIRE(runner.step_closed_loop_tick(&loop_ms_1));
    const auto kin_1 = runner.last_kinematics_telemetry();
    SC_P1_REQUIRE(HAL::ActuatorFramePacker::verify_even_parity(kin_1.last_packed_frame.raw));
    SC_P1_REQUIRE(kin_1.last_packed_frame.actuation_gate());

    const float dx_world = kin_1.target_world_mm[0] - kin_0.target_world_mm[0];
    const float dy_world = kin_1.target_world_mm[1] - kin_0.target_world_mm[1];
    const float dz_world = kin_1.target_world_mm[2] - kin_0.target_world_mm[2];
    SC_P1_REQUIRE(std::abs(dx_world - 1.5f) < 0.02f);
    SC_P1_REQUIRE(std::abs(dy_world - (-0.8f)) < 0.02f);
    SC_P1_REQUIRE(std::abs(dz_world) < 0.02f);

    const float dx_act = kin_1.target_actuator_mm[0] - kin_0.target_actuator_mm[0];
    const float dy_act = kin_1.target_actuator_mm[1] - kin_0.target_actuator_mm[1];
    SC_P1_REQUIRE(std::abs(dx_act - 1.5f) < 0.02f);
    SC_P1_REQUIRE(std::abs(dy_act - (-0.8f)) < 0.02f);

    // Verify F-theta compensated PackedActuatorFrame XY2-100 16-bit DAC shift matches analytical FThetaCompensator
    Ablation::FThetaCompensator ref_ftheta;
    int16_t exp_gx0 = 0, exp_gy0 = 0;
    int16_t exp_gx1 = 0, exp_gy1 = 0;
    SC_P1_REQUIRE(ref_ftheta.forward_compensate(
        kin_0.clamped_actuator_mm[0], kin_0.clamped_actuator_mm[1], exp_gx0, exp_gy0));
    SC_P1_REQUIRE(ref_ftheta.forward_compensate(
        kin_1.clamped_actuator_mm[0], kin_1.clamped_actuator_mm[1], exp_gx1, exp_gy1));

    SC_P1_REQUIRE(kin_0.last_packed_frame.ch_a() == exp_gx0);
    SC_P1_REQUIRE(kin_0.last_packed_frame.ch_b() == exp_gy0);
    SC_P1_REQUIRE(kin_1.last_packed_frame.ch_a() == exp_gx1);
    SC_P1_REQUIRE(kin_1.last_packed_frame.ch_b() == exp_gy1);

    const int32_t delta_ch_a = static_cast<int32_t>(kin_1.last_packed_frame.ch_a()) -
                               static_cast<int32_t>(kin_0.last_packed_frame.ch_a());
    const int32_t delta_ch_b = static_cast<int32_t>(kin_1.last_packed_frame.ch_b()) -
                               static_cast<int32_t>(kin_0.last_packed_frame.ch_b());
    // Verify physical inverse-compensated XY2-100 DAC shift recovers exact (+1.500 mm, -0.800 mm) within < 5 um
    float rec_x0 = 0.0f, rec_y0 = 0.0f;
    float rec_x1 = 0.0f, rec_y1 = 0.0f;
    SC_P1_REQUIRE(ref_ftheta.inverse_compensate(
        kin_0.last_packed_frame.ch_a(), kin_0.last_packed_frame.ch_b(), rec_x0, rec_y0));
    SC_P1_REQUIRE(ref_ftheta.inverse_compensate(
        kin_1.last_packed_frame.ch_a(), kin_1.last_packed_frame.ch_b(), rec_x1, rec_y1));
    SC_P1_REQUIRE(delta_ch_a > 0 && delta_ch_b < 0);
    SC_P1_REQUIRE(std::abs((rec_x1 - rec_x0) - 1.5f) < 0.005f);
    SC_P1_REQUIRE(std::abs((rec_y1 - rec_y0) - (-0.8f)) < 0.005f);

    std::cout << "         -> SE(3) shift (+1.5, -0.8, 0.0) mm => PackedActuatorFrame d_ch_a="
              << delta_ch_a << " counts, d_ch_b=" << delta_ch_b << " counts\n";

    // Apply 90-degree Z-axis rotation in T_world_to_actuator: x_act = -y_world, y_act = +x_world
    const std::array<float, 16> rot90_z = {
        0.0f, -1.0f, 0.0f, 0.0f,
        1.0f,  0.0f, 0.0f, 0.0f,
        0.0f,  0.0f, 1.0f, 0.0f,
        0.0f,  0.0f, 0.0f, 1.0f
    };
    runner.set_world_to_actuator_transform(rot90_z);

    steerable_oct->set_sensor_to_world_translation_mm(0.0f, 0.0f, 0.0f);
    SC_P1_REQUIRE(runner.step_closed_loop_tick());
    const auto rot_0 = runner.last_kinematics_telemetry();

    steerable_oct->set_sensor_to_world_translation_mm(+1.5f, -0.8f, 0.0f);
    SC_P1_REQUIRE(runner.step_closed_loop_tick());
    const auto rot_1 = runner.last_kinematics_telemetry();

    // Under 90-deg Z rotation: dx_act = -(-0.8) = +0.8 mm, dy_act = +1.5 mm
    SC_P1_REQUIRE(std::abs((rot_1.target_actuator_mm[0] - rot_0.target_actuator_mm[0]) - 0.8f) < 0.02f);
    SC_P1_REQUIRE(std::abs((rot_1.target_actuator_mm[1] - rot_0.target_actuator_mm[1]) - 1.5f) < 0.02f);

    // Registration residual breach (> max_registration_error_um) MUST trigger SAF-01 registration veto!
    runner.set_max_registration_error_um(75.0f);
    runner.inject_registration_residual_um(125.0f);
    SC_P1_REQUIRE(!runner.step_closed_loop_tick());
    const auto veto_kin = runner.last_kinematics_telemetry();
    SC_P1_REQUIRE(veto_kin.registration_veto_triggered);
    SC_P1_REQUIRE(!veto_kin.last_packed_frame.actuation_gate());

    std::cout << "         -> PASS\n";
}

} // namespace

int main() {
    std::cout << "====================================================================================\n";
    std::cout << "   SurgicalCore Phase 1B: Root-CA Crypto, NVMe WAL, RT Pacer & SE(3) Kinematics     \n";
    std::cout << "====================================================================================\n";

    test_onnx_root_ca_and_zero_toctou_buffer_loading();
    test_blackbox_wal_persistence_and_sealed_identity_key();
    test_realtime_thread_guard_and_zero_heap_registration();
    test_procedure_profile_runner_se3_closed_loop_shift();

    std::cout << "====================================================================================\n";
    std::cout << "   ALL PHASE 1B CRYPTO, NVME WAL, REAL-TIME & SE(3) TESTS PASSED (100% VERIFIED)    \n";
    std::cout << "====================================================================================\n";
    return 0;
}
