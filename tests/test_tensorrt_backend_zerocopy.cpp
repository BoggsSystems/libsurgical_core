#include "tensorrt_inference_backend.hpp"
#include "onnx_container_guard.hpp"
#include "svo_volume.hpp"
#include "tissue_composer.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#ifndef SURGICAL_CORE_TEST_ROOT_DIR
#define SURGICAL_CORE_TEST_ROOT_DIR "."
#endif

#define SC_TRT_REQUIRE(cond)                                                                         \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            std::cerr << "[TENSORRT BACKEND TEST FAILED] " #cond " at " << __FILE__ << ":" << __LINE__ \
                      << "\n";                                                                       \
            std::exit(1);                                                                            \
        }                                                                                            \
    } while (false)

namespace {

#pragma pack(push, 1)
struct TestSc10Header {
    char     magic[4];
    uint64_t frame_seq;
    uint64_t hw_timestamp_ns;
    uint16_t frag_idx;
    uint16_t total_frags;
    uint32_t frag_offset_bytes;
    uint32_t frag_payload_bytes;
    uint32_t total_frame_bytes;
    uint8_t  modality_code;
    uint8_t  dtype_code;
    uint16_t flags;
    uint32_t dims[4];
    float    voxel_um[3];
    float    confidence;
};
#pragma pack(pop)
static_assert(sizeof(TestSc10Header) == 72, "TestSc10Header must be 72 bytes");

} // namespace

int main() {
    std::cout << "[TEST] TensorRtInferenceBackend Zero-Copy (OnnxContainerGuard, NvBufSurface, AF_XDP, WCET)...\n";

    using namespace SurgicalCore::AI;
    using namespace SurgicalCore::Reconstruction;
    using namespace SurgicalCore::Simulation;

    const auto onnx_path = std::filesystem::path(SURGICAL_CORE_TEST_ROOT_DIR) / "models" / "micro_unet3d_64.onnx";
    SC_TRT_REQUIRE(std::filesystem::exists(onnx_path));
    const std::string onnx_sha256 = OnnxContainerGuard::compute_file_sha256_hex(onnx_path.string());
    SC_TRT_REQUIRE(onnx_sha256.size() == 64U);

    // 1. Setup Root-CA + Technician cert for OnnxContainerGuard
    OnnxContainerGuard::clear_trusted_authorities();
    std::string ca_priv, ca_pub, ca_cert;
    SC_TRT_REQUIRE(OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(ca_priv, ca_pub));
    SC_TRT_REQUIRE(OnnxContainerGuard::issue_x509_cert_p256_pem(
        "SC200 Test Root CA", ca_pub, "SC200 Test Root CA", ca_priv, true, ca_cert));
    SC_TRT_REQUIRE(OnnxContainerGuard::enroll_trusted_signer_pubkey_pem(ca_cert));
    OnnxContainerGuard::set_require_pinned_authority(true);

    std::string tech_priv, tech_pub, tech_cert;
    SC_TRT_REQUIRE(OnnxContainerGuard::generate_ecdsa_p256_keypair_pem(tech_priv, tech_pub));
    SC_TRT_REQUIRE(OnnxContainerGuard::issue_x509_cert_p256_pem(
        "Clinical Engineer", tech_pub, "SC200 Test Root CA", ca_priv, false, tech_cert));

    ModelConfig cfg{};
    cfg.backend = BackendType::TENSORRT_CUDA;
    cfg.precision = Precision::FP16;
    cfg.probability_threshold = 0.50f;
    TensorRtInferenceBackend backend(cfg);

    // 2. Bright-line regulatory veto: synthetic ONNX MUST be rejected in PHYSICAL_SILICON mode
    OnnxContainerManifest synth_manifest{};
    synth_manifest.onnx_path = onnx_path.string();
    synth_manifest.expected_sha256_hex = onnx_sha256;
    synth_manifest.is_synthetic_benchmark_only = true;
    synth_manifest.customer_signoff_id = "CUST-SYNTH-ATTEMPT";
    synth_manifest.technician_pubkey_pem = tech_pub;
    synth_manifest.technician_cert_pem = tech_cert;
    synth_manifest.technician_ecdsa_sig_hex =
        OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(onnx_sha256, synth_manifest.customer_signoff_id, tech_priv);

    std::string reason;
    SC_TRT_REQUIRE(!backend.initialize_from_guarded_onnx(
        synth_manifest, ExecutionTargetMode::PHYSICAL_SILICON, reason));
    SC_TRT_REQUIRE(reason.find("BRIGHT_LINE_VETO") != std::string::npos);
    SC_TRT_REQUIRE(!backend.has_verified_model_buffer());

    // 3. Zero-TOCTOU initialization from verified RAM bytes (delete temp file after verification!)
    const auto temp_onnx = std::filesystem::temp_directory_path() / "sc200_trt_zero_toctou.onnx";
    std::filesystem::copy_file(onnx_path, temp_onnx, std::filesystem::copy_options::overwrite_existing);

    OnnxContainerManifest valid_manifest = synth_manifest;
    valid_manifest.onnx_path = temp_onnx.string();
    valid_manifest.is_synthetic_benchmark_only = false;
    valid_manifest.customer_signoff_id = "CUST-SC200-CLINICAL-01";
    valid_manifest.technician_ecdsa_sig_hex =
        OnnxContainerGuard::sign_manifest_ecdsa_p256_hex(onnx_sha256, valid_manifest.customer_signoff_id, tech_priv);

    SC_TRT_REQUIRE(backend.initialize_from_guarded_onnx(
        valid_manifest, ExecutionTargetMode::PHYSICAL_SILICON, reason));
    std::error_code ec;
    std::filesystem::remove(temp_onnx, ec);
    SC_TRT_REQUIRE(backend.has_verified_model_buffer());
    SC_TRT_REQUIRE(backend.verified_model_size_bytes() == std::filesystem::file_size(onnx_path));

    // 4. NvBufSurface DMA-BUF zero-copy path (32x32x32 deterministic tissue phantom)
    constexpr uint32_t W = 32, H = 32, D = 32;
    std::vector<float> surface_buf(static_cast<size_t>(W) * H * D, 20.0f);
    for (uint32_t y = 10; y < 22; ++y) {
        for (uint32_t z = 18; z < 28; ++z) {
            for (uint32_t x = 10; x < 22; ++x) {
                surface_buf[(static_cast<size_t>(y) * D + z) * W + x] = 82.0f; // Strong malignant lesion
            }
        }
    }

    NvBufSurfaceDmaBufDescriptor nvbuf{};
    nvbuf.dmabuf_fd = 42;
    nvbuf.width = W;
    nvbuf.height = H;
    nvbuf.depth = D;
    nvbuf.pitch_bytes = W * sizeof(float);
    nvbuf.voxel_pitch_um = {1.5f, 1.5f, 1.5f};
    nvbuf.mapped_host_ptr = surface_buf.data();

    VoxelProbabilityMap prob_map;
    SC_TRT_REQUIRE(backend.infer_from_nvbufsurface(nvbuf, prob_map, reason));
    SC_TRT_REQUIRE(prob_map.total_voxels() == static_cast<size_t>(W) * H * D);
    SC_TRT_REQUIRE(backend.get_telemetry().tumor_voxels_detected > 500);

    // Invalid NvBufSurface pitch must fail cleanly
    NvBufSurfaceDmaBufDescriptor bad_nvbuf = nvbuf;
    bad_nvbuf.pitch_bytes = 4U;
    SC_TRT_REQUIRE(!backend.infer_from_nvbufsurface(bad_nvbuf, prob_map, reason));

    // 5. AF_XDP UMEM zero-copy "SC10" ring frame ingestion
    constexpr uint32_t UW = 16, UH = 16, UD = 16;
    const uint32_t payload_bytes = UW * UH * UD * sizeof(float);
    const size_t offset = 256;
    std::vector<uint8_t> umem_ring(offset + sizeof(TestSc10Header) + payload_bytes + 128, 0);

    TestSc10Header hdr{};
    std::memcpy(hdr.magic, "SC10", 4);
    hdr.frame_seq = 77;
    hdr.hw_timestamp_ns = 123456789ULL;
    hdr.frag_idx = 0;
    hdr.total_frags = 1;
    hdr.frag_offset_bytes = 0;
    hdr.frag_payload_bytes = payload_bytes;
    hdr.total_frame_bytes = payload_bytes;
    hdr.dims[0] = UW;
    hdr.dims[1] = UH;
    hdr.dims[2] = UD;
    hdr.dims[3] = 1;
    hdr.voxel_um[0] = 1.5f;
    hdr.voxel_um[1] = 1.5f;
    hdr.voxel_um[2] = 2.0f;
    hdr.confidence = 0.99f;

    std::memcpy(umem_ring.data() + offset, &hdr, sizeof(hdr));
    auto* umem_voxels = reinterpret_cast<float*>(umem_ring.data() + offset + sizeof(hdr));
    for (uint32_t y = 4; y < 12; ++y) {
        for (uint32_t z = 10; z < 15; ++z) {
            for (uint32_t x = 4; x < 12; ++x) {
                umem_voxels[(static_cast<size_t>(y) * UD + z) * UW + x] = 85.0f;
            }
        }
    }

    AfXdpUmemDescriptor umem_desc{};
    umem_desc.umem_base = umem_ring.data();
    umem_desc.umem_size_bytes = umem_ring.size();
    umem_desc.rx_ring_fd = 9;

    AfXdpFrameSlice slice{};
    slice.umem_offset = offset;
    slice.length_bytes = sizeof(TestSc10Header) + payload_bytes;

    VoxelProbabilityMap xdp_map;
    SC_TRT_REQUIRE(backend.ingest_af_xdp_umem_frame(umem_desc, slice, xdp_map, reason));
    SC_TRT_REQUIRE(xdp_map.total_voxels() == static_cast<size_t>(UW) * UH * UD);
    SC_TRT_REQUIRE(backend.get_telemetry().tumor_voxels_detected > 100);

    // Out-of-bounds UMEM slice must be rejected
    AfXdpFrameSlice bad_slice{umem_ring.size() - 16, 128};
    SC_TRT_REQUIRE(!backend.ingest_af_xdp_umem_frame(umem_desc, bad_slice, xdp_map, reason));

    // 6. Standard SVOVolume + MarginMesh + DepthProfile + WCET stats check
    PhantomRecipe recipe{};
    recipe.width_voxels = 32;
    recipe.height_voxels = 32;
    recipe.depth_voxels = 32;
    recipe.tumor_type = TumorType::SOLID_NODULAR;
    recipe.tumor_center_um = {19.0f, 19.0f, 22.0f};
    recipe.tumor_radius_um = 9.0f;
    TissueComposer composer;
    TissueVolume sim_vol = composer.generate_phantom(recipe);
    SVOVolume svo(32, 32, 32, {1.2f, 1.2f, 1.2f});
    for (uint32_t y = 0; y < 32; ++y) {
        for (uint32_t x = 0; x < 32; ++x) {
            for (uint32_t z = 0; z < 32; ++z) {
                const auto s = sim_vol.get_sample(x, y, z);
                svo.set_voxel(x, y, z, s.backscatter_efficiency * 500.0f + 25.0f);
            }
        }
    }

    VoxelProbabilityMap svo_map;
    SC_TRT_REQUIRE(backend.segment_volume(svo, svo_map));
    MarginMesh mesh;
    SC_TRT_REQUIRE(backend.extract_margin_mesh(svo_map, mesh));
    SC_TRT_REQUIRE(!mesh.vertices.empty());
    DepthProfile profile{};
    SC_TRT_REQUIRE(backend.calculate_depth_profile(svo_map, profile));
    SC_TRT_REQUIRE(profile.max_invasion_depth_um > 0.0f);

    const auto wcet = backend.get_wcet_stats();
    SC_TRT_REQUIRE(wcet.cpu_fallback_runs >= 3);
    SC_TRT_REQUIRE(wcet.mean_latency_ms > 0.0);
    // On non-CUDA macOS host, orin_sm87_wcet_verified remains false (IRON-BIRD-VERIFY)
    if (!wcet.tensorrt_hardware_active) {
        SC_TRT_REQUIRE(!wcet.orin_sm87_wcet_verified);
        SC_TRT_REQUIRE(!backend.capture_cuda_graph(reason));
        SC_TRT_REQUIRE(reason.find("IRON-BIRD-VERIFY") != std::string::npos);
    }

    OnnxContainerGuard::clear_trusted_authorities();
    std::cout << "[PASS] TensorRtInferenceBackend zero-copy & fallback verified.\n";
    return 0;
}
