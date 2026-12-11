#include "lab_adapters/thorlabs_oct_driver.hpp"
#include "lab_adapters/verasonics_us_driver.hpp"
#include "sensor_multiplexer_ring.hpp"

#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace SurgicalCore::HAL;

namespace {

constexpr uint32_t kDim = 64U;
constexpr size_t   kVoxelCount = static_cast<size_t>(kDim) * kDim * kDim;
constexpr size_t   kFloatVolumeBytes = kVoxelCount * sizeof(float);

std::string resolve_mock_path(const char* env_name, const char* fallback_define) {
    if (const char* env = std::getenv(env_name)) {
        if (env[0] != '\0') {
            return std::string(env);
        }
    }
    return std::string(fallback_define);
}

void verify_synthetic_volume(const SensorFrameHeader& hdr) {
    assert(hdr.dims[0] == kDim);
    assert(hdr.dims[1] == kDim);
    assert(hdr.dims[2] == kDim);
    assert(hdr.dims[3] == 1U);
    assert(hdr.dtype_code == static_cast<uint8_t>(SensorDType::FLOAT32));
    assert(hdr.data_bytes == kFloatVolumeBytes);
    assert(hdr.zero_copy_data_ptr != nullptr);
    assert(hdr.hw_timestamp_ns > 0ULL);

    const auto* v = static_cast<const float*>(hdr.zero_copy_data_ptr);
    const float air_v   = v[(2U * kDim + 32U) * kDim + 32U];
    const float path_v  = v[(18U * kDim + 32U) * kDim + 32U];
    const float path_v2 = v[(26U * kDim + 10U) * kDim + 15U];
    const float floor_v = v[(48U * kDim + 32U) * kDim + 32U];
    const float floor_v2 = v[(60U * kDim + 5U) * kDim + 7U];

    assert(std::fabs(air_v - 0.04f) < 1e-5f);
    assert(std::fabs(path_v - 0.88f) < 1e-5f);
    assert(std::fabs(path_v2 - 0.88f) < 1e-5f);
    assert(std::fabs(floor_v - 0.96f) < 1e-5f);
    assert(std::fabs(floor_v2 - 0.96f) < 1e-5f);
}

// ---------------------------------------------------------------------------
// Test 1: Real dlopen() against mock_spectralradar_sdk & mock_verasonics_sdk
// ---------------------------------------------------------------------------
void test_dlopen_mock_sdks_and_json_factories() {
    std::cout << "[TEST 1] Real dlopen() against Mock SpectralRadar OCT & Verasonics US SDKs...\n";

    const std::string oct_lib = resolve_mock_path("MOCK_SPECTRALRADAR_PATH", MOCK_SPECTRALRADAR_PATH);
    const std::string us_lib  = resolve_mock_path("MOCK_VERASONICS_PATH", MOCK_VERASONICS_PATH);

    const std::string oct_json =
        "{\"sdk_library_path\":\"" + oct_lib +
        "\",\"device_uri\":\"spectralradar://0\",\"nominal_rate_hz\":120,"
        "\"dtype\":\"float32\",\"max_dim_x\":64,\"max_dim_y\":64,\"max_dim_z\":64}";
    auto oct_drv = create_thorlabs_oct_from_json(oct_json);
    assert(oct_drv != nullptr);
    assert(oct_drv->modality() == SensorModality::OCT_VOLUMETRIC);
    assert(oct_drv->is_volumetric());
    assert(oct_drv->nominal_rate_hz() == 120U);
    assert(oct_drv->start());
    assert(oct_drv->slab_capacity_bytes() == kFloatVolumeBytes);

    // Poll 12 frames (> 8 slabs) to verify slab ring wraparound and zero-copy pointers
    const void* first_slab_ptr = nullptr;
    for (uint64_t i = 1; i <= 12ULL; ++i) {
        SensorFrameHeader hdr{};
        assert(oct_drv->poll_next_frame(hdr));
        assert(hdr.frame_seq == i);
        assert(hdr.modality == SensorModality::OCT_VOLUMETRIC);
        assert(std::fabs(hdr.voxel_um[0] - 39.0f) < 1e-4f);
        assert(std::fabs(hdr.voxel_um[2] - 15.0f) < 1e-4f);
        verify_synthetic_volume(hdr);
        if (i == 1ULL) {
            first_slab_ptr = hdr.zero_copy_data_ptr;
        } else if (i == 9ULL) {
            // Slab 0 reused after 8 frames without reallocation
            assert(hdr.zero_copy_data_ptr == first_slab_ptr);
        }
    }
    assert(oct_drv->frames_ingested() == 12ULL);
    assert(oct_drv->rejected_frames() == 0ULL);
    oct_drv->stop();
    assert(!oct_drv->is_running());

    // Verify UINT16 raw spectral fringe ingestion via dlopen
    ThorlabsOctConfig fringe_cfg{};
    fringe_cfg.sdk_library_path = oct_lib;
    fringe_cfg.device_uri       = "spectralradar://fringe_u16";
    fringe_cfg.expected_dtype   = SensorDType::UINT16;
    ThorlabsOctDriver fringe_drv(fringe_cfg);
    assert(fringe_drv.start());
    SensorFrameHeader fringe_hdr{};
    assert(fringe_drv.poll_next_frame(fringe_hdr));
    assert(fringe_hdr.dtype_code == static_cast<uint8_t>(SensorDType::UINT16));
    assert(fringe_hdr.data_bytes == kVoxelCount * sizeof(uint16_t));
    const auto* u16_ptr = static_cast<const uint16_t*>(fringe_hdr.zero_copy_data_ptr);
    assert(u16_ptr[0] == 2048U);
    assert(u16_ptr[1] == static_cast<uint16_t>(2048U + 37U));
    fringe_drv.stop();

    // Verasonics Vantage C-SDK dlopen verification
    const std::string us_json =
        "{\"backend\":\"c_sdk\",\"sdk_library_path\":\"" + us_lib +
        "\",\"device_uri\":\"vantage://0\",\"nominal_rate_hz\":60}";
    auto us_drv = create_verasonics_us_from_json(us_json);
    assert(us_drv != nullptr);
    assert(us_drv->modality() == SensorModality::ULTRASOUND_3D_PA);
    assert(us_drv->is_volumetric());
    assert(us_drv->nominal_rate_hz() == 60U);
    assert(us_drv->start());

    for (uint64_t i = 1; i <= 10ULL; ++i) {
        SensorFrameHeader hdr{};
        assert(us_drv->poll_next_frame(hdr));
        assert(hdr.frame_seq == i);
        assert(hdr.modality == SensorModality::ULTRASOUND_3D_PA);
        assert(std::fabs(hdr.voxel_um[0] - 250.0f) < 1e-4f);
        verify_synthetic_volume(hdr);
    }
    assert(us_drv->frames_ingested() == 10ULL);
    us_drv->stop();

    std::cout << "         -> PASS\n";
}

// ---------------------------------------------------------------------------
// Test 2: POSIX SHM ("VSNXSHM1") Zero-Copy Streaming + Torn-Read Seqlock Test
// ---------------------------------------------------------------------------
void test_posix_shm_zero_copy_and_torn_read_seqlock() {
    std::cout << "[TEST 2] POSIX SHM ('VSNXSHM1') Zero-Copy Streaming & Torn-Read Seqlock...\n";

    // Keep shm_name <= 30 chars starting with '/' for macOS XNU compatibility
    const std::string bad_long_name = "/sc_verasonics_name_exceeds_thirty_characters";
    assert(bad_long_name.size() > 30U);
    {
        VerasonicsUsConfig bad_cfg{};
        bad_cfg.backend  = VerasonicsTransportBackend::POSIX_SHM_VANTAGE;
        bad_cfg.shm_name = bad_long_name;
        VerasonicsUsDriver bad_drv(bad_cfg);
        assert(!bad_drv.start());
    }

    const std::string shm_name = "/sc_vsnx_t_" + std::to_string(::getpid() % 10000);
    assert(shm_name.size() <= 30U);
    (void)::shm_unlink(shm_name.c_str());

    const std::string shm_json =
        "{\"backend\":\"posix_shm\",\"shm_name\":\"" + shm_name +
        "\",\"shm_ring_slots\":2,\"create_shm_if_missing\":true,\"unlink_shm_on_stop\":true}";
    auto us_shm = create_verasonics_us_from_json(shm_json);
    assert(us_shm->start());
    assert(us_shm->mapped_shm_bytes() > kFloatVolumeBytes * 2U);

    // No frame published yet
    SensorFrameHeader empty_hdr{};
    assert(!us_shm->poll_next_frame(empty_hdr));

    std::vector<float> synth_vol(kVoxelCount, 0.04f);
    for (uint32_t z = 0; z < kDim; ++z) {
        const float val = (z >= 48U) ? 0.96f : ((z >= 12U && z <= 26U) ? 0.88f : ((z >= 27U) ? 0.25f : 0.04f));
        std::fill(synth_vol.begin() + static_cast<ptrdiff_t>(z * kDim * kDim),
                  synth_vol.begin() + static_cast<ptrdiff_t>((z + 1U) * kDim * kDim),
                  val);
    }

    assert(VerasonicsUsDriver::publish_vantage_shm_volume(
        shm_name, 1ULL, 123456789ULL, kDim, kDim, kDim, 1U,
        SensorDType::FLOAT32, synth_vol.data(), kFloatVolumeBytes, 0.98f));

    SensorFrameHeader shm_hdr{};
    assert(us_shm->poll_next_frame(shm_hdr));
    assert(shm_hdr.frame_seq == 1ULL);
    assert(shm_hdr.hw_timestamp_ns == 123456789ULL);
    verify_synthetic_volume(shm_hdr);

    // Deterministic Torn-Read Seqlock Simulation:
    // Attach independently to SHM, bump published_frame_seq to 2 with ODD commit_version
    {
        const int fd = ::shm_open(shm_name.c_str(), O_RDWR, 0666);
        assert(fd >= 0);
        struct stat st{};
        assert(::fstat(fd, &st) == 0);
        void* base = ::mmap(nullptr, static_cast<size_t>(st.st_size),
                            PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        ::close(fd);
        assert(base != MAP_FAILED);

        auto* ctrl = static_cast<VantageShmControlHeader*>(base);
        assert(std::memcmp(ctrl->magic, "VSNXSHM1", 8) == 0);

        const uint32_t slot_idx = 1U;
        auto& desc = ctrl->slots[slot_idx];
        // Set odd version simulating producer mid-write
        desc.commit_version.store(5ULL, std::memory_order_release);
        ctrl->published_slot_index.store(slot_idx, std::memory_order_release);
        ctrl->published_frame_seq.store(2ULL, std::memory_order_release);

        SensorFrameHeader torn_hdr{};
        assert(!us_shm->poll_next_frame(torn_hdr));
        assert(us_shm->torn_read_count() >= 1ULL);

        // Complete the write and commit even version
        const size_t slot_offset =
            static_cast<size_t>(ctrl->payload_region_offset) +
            static_cast<size_t>(slot_idx) * static_cast<size_t>(ctrl->slot_capacity_bytes);
        std::memcpy(static_cast<uint8_t*>(base) + slot_offset, synth_vol.data(), kFloatVolumeBytes);
        desc.frame_seq           = 2ULL;
        desc.hw_timestamp_ns     = 223456789ULL;
        desc.dim_x               = kDim;
        desc.dim_y               = kDim;
        desc.dim_z               = kDim;
        desc.channels            = 1U;
        desc.payload_bytes       = static_cast<uint32_t>(kFloatVolumeBytes);
        desc.modality_code       = static_cast<uint8_t>(SensorModality::ULTRASOUND_3D_PA);
        desc.dtype_code          = static_cast<uint8_t>(SensorDType::FLOAT32);
        desc.ecg_rwave_in_window = 1U;
        desc.confidence          = 0.97f;
        desc.voxel_um[0]         = 250.0f;
        desc.voxel_um[1]         = 250.0f;
        desc.voxel_um[2]         = 250.0f;
        std::atomic_thread_fence(std::memory_order_release);
        desc.commit_version.store(6ULL, std::memory_order_release);

        assert(us_shm->poll_next_frame(torn_hdr));
        assert(torn_hdr.frame_seq == 2ULL);
        verify_synthetic_volume(torn_hdr);

        ::munmap(base, static_cast<size_t>(st.st_size));
    }

    // Concurrent multi-thread SHM seqlock stress test (no torn frames accepted)
    std::atomic<bool> stop_prod{false};
    std::thread producer([&]() {
        std::vector<float> buf(kVoxelCount);
        for (uint64_t seq = 3ULL; seq <= 40ULL && !stop_prod.load(std::memory_order_relaxed); ++seq) {
            const float tag = static_cast<float>(seq);
            std::fill(buf.begin(), buf.end(), tag);
            (void)VerasonicsUsDriver::publish_vantage_shm_volume(
                shm_name, seq, seq * 1000ULL, kDim, kDim, kDim, 1U,
                SensorDType::FLOAT32, buf.data(), kFloatVolumeBytes, 0.99f);
            std::this_thread::sleep_for(std::chrono::microseconds(150));
        }
        stop_prod.store(true, std::memory_order_release);
    });

    uint64_t valid_concurrent = 0;
    while (!stop_prod.load(std::memory_order_acquire)) {
        SensorFrameHeader h{};
        if (us_shm->poll_next_frame(h)) {
            const auto* v = static_cast<const float*>(h.zero_copy_data_ptr);
            const float expected = static_cast<float>(h.frame_seq);
            // Verify first and last voxel belong to the exact same frame_seq (tear-free!)
            assert(std::fabs(v[0] - expected) < 1e-5f);
            assert(std::fabs(v[kVoxelCount - 1U] - expected) < 1e-5f);
            ++valid_concurrent;
        }
    }
    producer.join();
    assert(valid_concurrent >= 1ULL);

    us_shm->stop();
    std::cout << "         -> PASS (Zero-copy SHM, torn-read seqlock rejection, concurrent stress verified)\n";
}

// ---------------------------------------------------------------------------
// Test 3: Missing .dylib / Missing Symbol / Init Error Handling
// ---------------------------------------------------------------------------
void test_missing_dylib_and_symbol_errors() {
    std::cout << "[TEST 3] Missing .dylib & Missing Symbol Error Handling...\n";

    // Missing .dylib
    {
        ThorlabsOctConfig cfg{};
        cfg.sdk_library_path = "/nonexistent/path/libthorlabs_missing.dylib";
        ThorlabsOctDriver drv(cfg);
        assert(!drv.start());
        assert(!drv.is_running());
        assert(!drv.last_error().empty());
    }
    {
        VerasonicsUsConfig cfg{};
        cfg.backend = VerasonicsTransportBackend::C_SDK_DLOPEN;
        cfg.sdk_library_path = "/nonexistent/path/libverasonics_missing.dylib";
        VerasonicsUsDriver drv(cfg);
        assert(!drv.start());
        assert(!drv.is_running());
        assert(!drv.last_error().empty());
    }

    // Wrong library loaded -> missing expected C symbols
    const std::string us_lib  = resolve_mock_path("MOCK_VERASONICS_PATH", MOCK_VERASONICS_PATH);
    const std::string oct_lib = resolve_mock_path("MOCK_SPECTRALRADAR_PATH", MOCK_SPECTRALRADAR_PATH);
    {
        ThorlabsOctConfig cfg{};
        cfg.sdk_library_path = us_lib; // has vsnx_*, missing sr_*
        ThorlabsOctDriver drv(cfg);
        assert(!drv.start());
        assert(!drv.is_running());
        assert(drv.last_error().find("Missing symbol") != std::string::npos);
    }
    {
        VerasonicsUsConfig cfg{};
        cfg.backend = VerasonicsTransportBackend::C_SDK_DLOPEN;
        cfg.sdk_library_path = oct_lib; // has sr_*, missing vsnx_*
        VerasonicsUsDriver drv(cfg);
        assert(!drv.start());
        assert(!drv.is_running());
        assert(drv.last_error().find("Missing symbol") != std::string::npos);
    }

    std::cout << "         -> PASS\n";
}

// ---------------------------------------------------------------------------
// Test 4: NaN / Inf / Bad-Dimension Rejection (C-Table Injection & POSIX SHM)
// ---------------------------------------------------------------------------
enum class FaultMode : int {
    NONE = 0,
    NAN_VOXEL,
    INF_VOXEL,
    ZERO_DIM,
    OVERSIZED_DIM,
    OVERFLOW_DIM,
    NAN_MATRIX
};

std::atomic<int> g_fault_mode{0};
std::atomic<bool> g_inject_stall{false};
std::atomic<uint64_t> g_inject_seq{0};

int g_dummy_handle_storage = 1;

ThorlabsDevHandle fake_sr_init(const char*, int* err) {
    if (err) *err = 0;
    return &g_dummy_handle_storage;
}
void fake_sr_close(ThorlabsDevHandle) {}
int fake_sr_start(ThorlabsDevHandle, int) { return 0; }
int fake_sr_stop(ThorlabsDevHandle) { return 0; }
int fake_sr_acquire(ThorlabsDevHandle, void* out_buf, size_t max_bytes, ThorlabsVolumeMetadataC* meta) {
    if (g_inject_stall.load(std::memory_order_acquire)) {
        return 0;
    }
    const uint64_t seq = g_inject_seq.fetch_add(1, std::memory_order_relaxed) + 1ULL;
    meta->frame_seq           = seq;
    meta->hw_timestamp_ns     = 0ULL;
    meta->dim_x               = kDim;
    meta->dim_y               = kDim;
    meta->dim_z               = kDim;
    meta->channels            = 1U;
    meta->dtype_code          = static_cast<uint8_t>(SensorDType::FLOAT32);
    meta->ecg_rwave_in_window = 1U;
    meta->voxel_um[0]         = 39.0f;
    meta->voxel_um[1]         = 39.0f;
    meta->voxel_um[2]         = 15.0f;
    meta->confidence          = 0.99f;
    std::memset(meta->T_sensor_to_world, 0, sizeof(meta->T_sensor_to_world));
    meta->T_sensor_to_world[0] = meta->T_sensor_to_world[5] =
        meta->T_sensor_to_world[10] = meta->T_sensor_to_world[15] = 1.0f;
    meta->pose_delta_um[0] = meta->pose_delta_um[1] = meta->pose_delta_um[2] = 0.0f;

    if (max_bytes >= kFloatVolumeBytes) {
        auto* f = static_cast<float*>(out_buf);
        std::fill(f, f + kVoxelCount, 0.5f);
    }

    switch (static_cast<FaultMode>(g_fault_mode.load(std::memory_order_acquire))) {
        case FaultMode::NAN_VOXEL:
            static_cast<float*>(out_buf)[12345] = std::numeric_limits<float>::quiet_NaN();
            break;
        case FaultMode::INF_VOXEL:
            static_cast<float*>(out_buf)[999] = std::numeric_limits<float>::infinity();
            break;
        case FaultMode::ZERO_DIM:
            meta->dim_y = 0U;
            break;
        case FaultMode::OVERSIZED_DIM:
            meta->dim_x = 128U;
            break;
        case FaultMode::OVERFLOW_DIM:
            meta->dim_x = 0x10000U;
            meta->dim_y = 0x10000U;
            meta->dim_z = 0x10000U;
            break;
        case FaultMode::NAN_MATRIX:
            meta->T_sensor_to_world[3] = std::numeric_limits<float>::quiet_NaN();
            break;
        case FaultMode::NONE:
            break;
    }
    return 1;
}

void test_nan_and_bad_dimension_rejection() {
    std::cout << "[TEST 4] NaN / Inf / Bad-Dimension Rejection...\n";

    g_inject_stall.store(false, std::memory_order_release);
    g_inject_seq.store(0ULL, std::memory_order_release);

    ThorlabsOctConfig cfg{};
    cfg.injected_api.initDevice       = &fake_sr_init;
    cfg.injected_api.closeDevice      = &fake_sr_close;
    cfg.injected_api.startMeasurement = &fake_sr_start;
    cfg.injected_api.stopMeasurement  = &fake_sr_stop;
    cfg.injected_api.acquireVolume    = &fake_sr_acquire;

    ThorlabsOctDriver drv(cfg);
    assert(drv.start());

    const FaultMode faults[] = {
        FaultMode::NAN_VOXEL,
        FaultMode::INF_VOXEL,
        FaultMode::ZERO_DIM,
        FaultMode::OVERSIZED_DIM,
        FaultMode::OVERFLOW_DIM,
        FaultMode::NAN_MATRIX
    };

    SensorFrameHeader hdr{};
    for (const FaultMode fm : faults) {
        g_fault_mode.store(static_cast<int>(fm), std::memory_order_release);
        assert(!drv.poll_next_frame(hdr));
    }
    assert(drv.rejected_frames() == 6ULL);
    assert(drv.frames_ingested() == 0ULL);

    g_fault_mode.store(static_cast<int>(FaultMode::NONE), std::memory_order_release);
    assert(drv.poll_next_frame(hdr));
    assert(drv.frames_ingested() == 1ULL);
    drv.stop();

    // Also verify POSIX SHM rejects NaN voxel payloads
    const std::string shm_name = "/sc_vsnx_n_" + std::to_string(::getpid() % 10000);
    (void)::shm_unlink(shm_name.c_str());
    VerasonicsUsConfig shm_cfg{};
    shm_cfg.backend            = VerasonicsTransportBackend::POSIX_SHM_VANTAGE;
    shm_cfg.shm_name           = shm_name;
    shm_cfg.unlink_shm_on_stop = true;
    VerasonicsUsDriver us_drv(shm_cfg);
    assert(us_drv.start());

    std::vector<float> bad_vol(kVoxelCount, 0.25f);
    bad_vol[777] = std::numeric_limits<float>::quiet_NaN();
    assert(VerasonicsUsDriver::publish_vantage_shm_volume(
        shm_name, 1ULL, 0ULL, kDim, kDim, kDim, 1U,
        SensorDType::FLOAT32, bad_vol.data(), kFloatVolumeBytes, 0.99f));
    assert(!us_drv.poll_next_frame(hdr));
    assert(us_drv.rejected_frames() == 1ULL);
    us_drv.stop();

    std::cout << "         -> PASS\n";
}

// ---------------------------------------------------------------------------
// Test 5: >50 ms Stall Triggering SensorMultiplexerRing Staleness Veto
// ---------------------------------------------------------------------------
void test_multiplexer_staleness_veto_on_50ms_stall() {
    std::cout << "[TEST 5] >50 ms Stall Triggering SensorMultiplexerRing Staleness Veto...\n";

    g_fault_mode.store(static_cast<int>(FaultMode::NONE), std::memory_order_release);
    g_inject_stall.store(false, std::memory_order_release);
    g_inject_seq.store(0ULL, std::memory_order_release);

    const std::string oct_lib = resolve_mock_path("MOCK_SPECTRALRADAR_PATH", MOCK_SPECTRALRADAR_PATH);
    auto oct_drv = std::make_shared<ThorlabsOctDriver>(ThorlabsOctConfig{
        .sdk_library_path = oct_lib,
        .device_uri = "spectralradar://0"
    });

    const std::string shm_name = "/sc_vsnx_s_" + std::to_string(::getpid() % 10000);
    (void)::shm_unlink(shm_name.c_str());
    VerasonicsUsConfig us_cfg{};
    us_cfg.backend            = VerasonicsTransportBackend::POSIX_SHM_VANTAGE;
    us_cfg.shm_name           = shm_name;
    us_cfg.unlink_shm_on_stop = true;
    auto us_drv = std::make_shared<VerasonicsUsDriver>(us_cfg);

    SensorMultiplexerRing ring;
    // Default TTL is kDefaultMaxStalenessNs (50 ms)
    assert(ring.get_slot_max_staleness_ns(0) == 50'000'000ULL);
    assert(ring.get_slot_max_staleness_ns(1) == 50'000'000ULL);
    assert(ring.register_sensor(0, oct_drv));
    assert(ring.register_sensor(1, us_drv));
    assert(ring.start_all());

    std::vector<float> us_vol(kVoxelCount, 0.88f);
    assert(VerasonicsUsDriver::publish_vantage_shm_volume(
        shm_name, 1ULL, 0ULL, kDim, kDim, kDim, 1U,
        SensorDType::FLOAT32, us_vol.data(), kFloatVolumeBytes, 0.99f));

    assert(ring.poll_and_fuse_tick() > 0U);
    const auto fresh_snap = ring.get_fused_snapshot();
    assert(fresh_snap.has_volumetric_frame);
    assert(fresh_snap.has_secondary_volume);
    assert(fresh_snap.stale_slot_mask == 0U);
    assert(!fresh_snap.has_stale_critical_sensor);
    assert(fresh_snap.min_tracking_confidence > 0.95f);

    // Keep OCT (slot 0) streaming, stall Verasonics SHM (slot 1) for > 50 ms
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    assert(ring.poll_and_fuse_tick() > 0U);

    const auto stale_snap = ring.get_fused_snapshot();
    assert(stale_snap.has_stale_critical_sensor);
    assert((stale_snap.stale_slot_mask & (1U << 1)) != 0U);
    assert((stale_snap.stale_slot_mask & (1U << 0)) == 0U);
    assert(stale_snap.min_tracking_confidence == 0.0f); // Staleness veto zeros confidence

    // Also test OCT stall via C-table injection returning 0 frames for >50 ms
    ring.stop_all();
    SensorMultiplexerRing ring2;
    ThorlabsOctConfig oct_inj_cfg{};
    oct_inj_cfg.injected_api.initDevice       = &fake_sr_init;
    oct_inj_cfg.injected_api.closeDevice      = &fake_sr_close;
    oct_inj_cfg.injected_api.startMeasurement = &fake_sr_start;
    oct_inj_cfg.injected_api.stopMeasurement  = &fake_sr_stop;
    oct_inj_cfg.injected_api.acquireVolume    = &fake_sr_acquire;
    auto oct_inj = std::make_shared<ThorlabsOctDriver>(oct_inj_cfg);
    assert(ring2.register_sensor(0, oct_inj));
    assert(ring2.start_all());

    assert(ring2.poll_and_fuse_tick() > 0U);
    assert(!ring2.get_fused_snapshot().has_stale_critical_sensor);

    g_inject_stall.store(true, std::memory_order_release);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    assert(ring2.poll_and_fuse_tick() == 0U);
    const auto oct_stale = ring2.get_fused_snapshot();
    assert(oct_stale.has_stale_critical_sensor);
    assert((oct_stale.stale_slot_mask & (1U << 0)) != 0U);
    assert(oct_stale.min_tracking_confidence == 0.0f);

    ring2.stop_all();
    std::cout << "         -> PASS\n";
}

} // namespace

int main() {
    test_dlopen_mock_sdks_and_json_factories();
    test_posix_shm_zero_copy_and_torn_read_seqlock();
    test_missing_dylib_and_symbol_errors();
    test_nan_and_bad_dimension_rejection();
    test_multiplexer_staleness_veto_on_50ms_stall();
    std::cout << "ALL LabImagingSdkAdaptersTestSuite TESTS PASSED!\n";
    return 0;
}
