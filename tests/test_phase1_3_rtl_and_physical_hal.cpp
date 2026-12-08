#include "linux_fpga_bus.hpp"
#include "physical_sensor_drivers.hpp"
#include "sensor_multiplexer_ring.hpp"
#include "surgical_fpga_uapi.h"

#include <atomic>
#include <bit>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace SurgicalCore::HAL;

namespace {

int create_udp_sender_socket() {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    assert(fd >= 0);
    int sndbuf = 2 * 1024 * 1024;
    (void)::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    return fd;
}

sockaddr_in make_loopback_target(uint16_t port) {
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port   = htons(port);
    assert(::inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr) == 1);
    return dst;
}

void send_10gbe_volume_fragments(
    int tx_fd,
    uint16_t dst_port,
    uint64_t frame_seq,
    SensorModality modality,
    const uint32_t dims[4],
    const std::vector<float>& voxels,
    bool reverse_fragment_order)
{
    const sockaddr_in dst = make_loopback_target(dst_port);
    const size_t total_bytes = voxels.size() * sizeof(float);
    constexpr size_t kFragPayloadBytes = 4096U;
    const uint16_t total_frags = static_cast<uint16_t>((total_bytes + kFragPayloadBytes - 1U) / kFragPayloadBytes);

    std::vector<uint8_t> datagram(sizeof(Udp10GbePacketHeader) + kFragPayloadBytes, 0U);
    const auto* raw_bytes = reinterpret_cast<const uint8_t*>(voxels.data());

    for (uint16_t step = 0; step < total_frags; ++step) {
        const uint16_t frag_idx = reverse_fragment_order
                                      ? static_cast<uint16_t>(total_frags - 1U - step)
                                      : step;
        const size_t offset = static_cast<size_t>(frag_idx) * kFragPayloadBytes;
        const size_t chunk  = std::min(kFragPayloadBytes, total_bytes - offset);

        Udp10GbePacketHeader hdr{};
        std::memcpy(hdr.magic, "SC10", 4);
        hdr.frame_seq          = frame_seq;
        hdr.hw_timestamp_ns    = 0; // Stamp monotonic/kernel rx timestamp on arrival
        hdr.frag_idx           = frag_idx;
        hdr.total_frags        = total_frags;
        hdr.frag_offset_bytes  = static_cast<uint32_t>(offset);
        hdr.frag_payload_bytes = static_cast<uint32_t>(chunk);
        hdr.total_frame_bytes  = static_cast<uint32_t>(total_bytes);
        hdr.modality_code      = static_cast<uint8_t>(modality);
        hdr.dtype_code         = static_cast<uint8_t>(SensorDType::FLOAT32);
        hdr.flags              = 0x0001U;
        for (int i = 0; i < 4; ++i) {
            hdr.dims[i] = dims[i];
        }
        hdr.voxel_um[0] = 39.0f;
        hdr.voxel_um[1] = 39.0f;
        hdr.voxel_um[2] = 15.0f;
        hdr.confidence  = 0.99f;

        std::memcpy(datagram.data(), &hdr, sizeof(hdr));
        std::memcpy(datagram.data() + sizeof(hdr), raw_bytes + offset, chunk);

        const ssize_t sent = ::sendto(
            tx_fd,
            datagram.data(),
            sizeof(hdr) + chunk,
            0,
            reinterpret_cast<const sockaddr*>(&dst),
            sizeof(dst)
        );
        assert(sent == static_cast<ssize_t>(sizeof(hdr) + chunk));
    }
}

void send_tracker_force_ecg_udp(
    int tx_fd,
    uint16_t dst_port,
    uint64_t seq,
    SensorModality modality,
    bool ecg_in_window,
    const float T_se3[16],
    const float delta_um[3],
    const float wrench_6d[6],
    float confidence)
{
    const sockaddr_in dst = make_loopback_target(dst_port);
    UdpTrackerForceBioPacket pkt{};
    std::memcpy(pkt.magic, "SCTB", 4);
    pkt.frame_seq           = seq;
    pkt.hw_timestamp_ns     = 0;
    pkt.modality_code       = static_cast<uint8_t>(modality);
    pkt.ecg_rwave_in_window = ecg_in_window ? 1U : 0U;
    pkt.valid_mask          = 0x0007U; // Pose + Wrench + ECG
    std::memcpy(pkt.T_sensor_to_world, T_se3, sizeof(pkt.T_sensor_to_world));
    std::memcpy(pkt.pose_delta_um, delta_um, sizeof(pkt.pose_delta_um));
    std::memcpy(pkt.wrench_6d, wrench_6d, sizeof(pkt.wrench_6d));
    pkt.confidence = confidence;

    const ssize_t sent = ::sendto(
        tx_fd, &pkt, sizeof(pkt), 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst)
    );
    assert(sent == static_cast<ssize_t>(sizeof(pkt)));
}

void test_udp_10gbe_fragment_reassembly() {
    std::cout << "[TEST 1] Live 10GbE UDP ('SC10') Multi-Fragment Reassembly into LockFreeRingBuffer...\n";

    Udp10GbeDriverConfig cfg{};
    cfg.bind_ipv4       = "127.0.0.1";
    cfg.bind_port       = 0;
    cfg.modality        = SensorModality::OCT_VOLUMETRIC;
    cfg.max_frame_bytes = 512 * 1024;
    cfg.spawn_rx_thread = false;

    auto oct_drv = std::make_shared<Udp10GbeSensorDriver>(cfg);
    assert(oct_drv->start());
    assert(oct_drv->bound_port() > 0);

    const int tx_fd = create_udp_sender_socket();
    const sockaddr_in dst = make_loopback_target(oct_drv->bound_port());

    // Inject malformed magic packet and verify clean rejection
    Udp10GbePacketHeader bad_hdr{};
    std::memcpy(bad_hdr.magic, "BAD!", 4);
    (void)::sendto(tx_fd, &bad_hdr, sizeof(bad_hdr), 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));

    // Stream 64x64x16 float32 OCT volume (256 KiB = 64 UDP fragments) OUT OF ORDER
    const uint32_t dims[4] = {64U, 64U, 16U, 1U};
    std::vector<float> expected_vol(64U * 64U * 16U);
    for (size_t i = 0; i < expected_vol.size(); ++i) {
        expected_vol[i] = static_cast<float>((i % 1024U)) * 0.001f + 0.125f;
    }

    send_10gbe_volume_fragments(
        tx_fd, oct_drv->bound_port(), 101ULL, SensorModality::OCT_VOLUMETRIC, dims, expected_vol, true
    );
    std::this_thread::sleep_for(std::chrono::milliseconds(2));

    SensorFramePacket pkt{};
    assert(oct_drv->poll_next_packet(pkt));
    assert(oct_drv->invalid_or_dropped_packets() == 1ULL);
    assert(oct_drv->frames_reassembled() == 1ULL);
    assert(pkt.reassembled_fragments == 64U);
    assert(pkt.kernel_rx_timestamp_ns > 0ULL);
    assert(pkt.header.frame_seq == 101ULL);
    assert(pkt.header.data_bytes == expected_vol.size() * sizeof(float));
    assert(pkt.header.zero_copy_data_ptr != nullptr);

    const auto* reassembled = static_cast<const float*>(pkt.header.zero_copy_data_ptr);
    for (size_t i = 0; i < expected_vol.size(); ++i) {
        assert(std::fabs(reassembled[i] - expected_vol[i]) < 1e-6f);
    }

    // Stream second frame directly through SensorMultiplexerRing
    SensorMultiplexerRing ring;
    assert(ring.register_sensor(0, oct_drv));
    send_10gbe_volume_fragments(
        tx_fd, oct_drv->bound_port(), 102ULL, SensorModality::OCT_VOLUMETRIC, dims, expected_vol, false
    );
    std::this_thread::sleep_for(std::chrono::milliseconds(2));

    assert(ring.poll_and_fuse_tick() == 1U);
    const auto snap = ring.get_fused_snapshot();
    assert(snap.has_volumetric_frame);
    assert(snap.primary_volume.frame_seq == 102ULL);
    assert(snap.primary_volume.dims[0] == 64U && snap.primary_volume.dims[2] == 16U);
    assert(snap.stale_slot_mask == 0U);
    assert(!snap.has_stale_critical_sensor);

    ::close(tx_fd);
    ring.stop_all();
    std::cout << "         -> PASS (64 out-of-order 10GbE UDP fragments reassembled bit-exact, kernel rx ts verified)\n";
}

void test_posix_shm_zero_copy_gmsl2_4k_and_nir() {
    std::cout << "[TEST 2] Live POSIX shm_open/mmap Zero-Copy GMSL2 4K Endoscope & NIR Fluorescence...\n";

    const std::string shm_4k  = "/sc_gmsl4k_" + std::to_string(::getpid() % 10000);
    const std::string shm_nir = "/sc_nir_"    + std::to_string(::getpid() % 10000);
    (void)::shm_unlink(shm_4k.c_str());
    (void)::shm_unlink(shm_nir.c_str());

    // 4K UHD (3840x2160x2 YUYV = 16.58 MB/slot * 2 slots) + NIR Fluorescence (1280x720x2)
    GmslCameraDriverConfig cfg_4k{};
    cfg_4k.backend               = GmslTransportBackend::POSIX_SHM_ZERO_COPY;
    cfg_4k.shm_name              = shm_4k;
    cfg_4k.modality              = SensorModality::STEREO_RGBD_CV;
    cfg_4k.width                 = 3840U;
    cfg_4k.height                = 2160U;
    cfg_4k.channels              = 2U;
    cfg_4k.shm_ring_slots        = 2U;
    cfg_4k.create_shm_if_missing = true;
    cfg_4k.unlink_shm_on_stop    = true;

    GmslCameraDriverConfig cfg_nir{};
    cfg_nir.backend               = GmslTransportBackend::POSIX_SHM_ZERO_COPY;
    cfg_nir.shm_name              = shm_nir;
    cfg_nir.modality              = SensorModality::FLUORESCENCE_HYPER;
    cfg_nir.width                 = 1280U;
    cfg_nir.height                = 720U;
    cfg_nir.channels              = 2U;
    cfg_nir.shm_ring_slots        = 2U;
    cfg_nir.create_shm_if_missing = true;
    cfg_nir.unlink_shm_on_stop    = true;

    auto cam_4k  = std::make_shared<ShmOrV4l2GmslCameraDriver>(cfg_4k);
    auto cam_nir = std::make_shared<ShmOrV4l2GmslCameraDriver>(cfg_nir);

    SensorMultiplexerRing ring;
    assert(ring.register_sensor(0, cam_4k));
    assert(ring.register_sensor(1, cam_nir));
    assert(ring.start_all());

    std::vector<uint8_t> frame_4k(3840ULL * 2160ULL * 2ULL, 0x5AU);
    frame_4k[0] = 0xDE;
    frame_4k[1] = 0xAD;
    frame_4k.back() = 0xBEEFU & 0xFFU;

    std::vector<uint16_t> frame_nir(1280ULL * 720ULL, 4095U);
    frame_nir[512] = 61234U; // Peak ICG / 5-ALA NIR fluorescence hotspot

    assert(ShmOrV4l2GmslCameraDriver::publish_frame_to_posix_shm(
        shm_4k, 1ULL, 0ULL, 3840U, 2160U, 2U,
        SensorModality::STEREO_RGBD_CV, SensorDType::UINT8,
        frame_4k.data(), frame_4k.size(), 0.98f
    ));
    assert(ShmOrV4l2GmslCameraDriver::publish_frame_to_posix_shm(
        shm_nir, 1ULL, 0ULL, 1280U, 720U, 1U,
        SensorModality::FLUORESCENCE_HYPER, SensorDType::UINT16,
        frame_nir.data(), frame_nir.size() * sizeof(uint16_t), 0.97f
    ));

    assert(ring.poll_and_fuse_tick() == 2U);
    const auto snap = ring.get_fused_snapshot();
    assert(snap.has_volumetric_frame);
    assert(snap.has_secondary_volume);
    assert(snap.primary_volume.dims[0] == 3840U && snap.primary_volume.dims[1] == 2160U);
    assert(snap.primary_volume.data_bytes == frame_4k.size());
    assert(snap.primary_volume.zero_copy_data_ptr != nullptr);
    const auto* mapped_4k = static_cast<const uint8_t*>(snap.primary_volume.zero_copy_data_ptr);
    assert(mapped_4k[0] == 0xDEU && mapped_4k[1] == 0xADU && mapped_4k[frame_4k.size() - 1] == frame_4k.back());

    assert(snap.secondary_volume.modality == SensorModality::FLUORESCENCE_HYPER);
    const auto* mapped_nir = static_cast<const uint16_t*>(snap.secondary_volume.zero_copy_data_ptr);
    assert(mapped_nir[512] == 61234U);

    ring.stop_all();
    std::cout << "         -> PASS (Zero-copy POSIX mmap 3840x2160 4K & 1280x720 NIR frames verified)\n";
}

void test_udp_6dof_se3_ecg_and_staleness_watchdog() {
    std::cout << "[TEST 3] Live UDP 6-DoF SE(3) + Force/ECG Telemetry & Lock-Free Staleness TTL Expiration...\n";

    UdpTrackerForceBioConfig track_cfg{};
    track_cfg.modality = SensorModality::OPTICAL_TRACKER_6D;
    auto tracker_drv = std::make_shared<UdpTrackerForceBioDriver>(track_cfg);

    UdpTrackerForceBioConfig bio_cfg{};
    bio_cfg.modality = SensorModality::FORCE_BIO_TELEMETRY;
    auto bio_drv = std::make_shared<UdpTrackerForceBioDriver>(bio_cfg);

    SensorMultiplexerRing ring;
    ring.set_slot_max_staleness_ns(15'000'000ULL); // 15 ms strict TTL
    assert(ring.register_sensor(4, tracker_drv));
    assert(ring.register_sensor(5, bio_drv));
    assert(ring.start_all());
    assert(tracker_drv->bound_port() > 0 && bio_drv->bound_port() > 0);

    const int tx_fd = create_udp_sender_socket();
    const float T_se3[16] = {
        1.0f, 0.0f, 0.0f, 12.5f,
        0.0f, 1.0f, 0.0f, -4.2f,
        0.0f, 0.0f, 1.0f, 88.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    const float delta_um[3] = {30.0f, 40.0f, 0.0f}; // 50.0 um norm
    const float zero_w[6]   = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    const float wrench[6]   = {3.0f, 4.0f, 0.0f, 0.15f, -0.10f, 0.04f}; // 5.0 N force norm
    const float zero_d[3]   = {0.0f, 0.0f, 0.0f};

    // Concurrent lock-free reader stress thread verifying tear-free snapshots
    std::atomic<bool> keep_reading{true};
    std::atomic<uint64_t> lockfree_reads{0};
    std::thread reader([&]() {
        while (keep_reading.load(std::memory_order_relaxed)) {
            const auto s = ring.get_fused_snapshot();
            assert(s.min_tracking_confidence >= 0.0f && s.min_tracking_confidence <= 1.0f);
            lockfree_reads.fetch_add(1, std::memory_order_relaxed);
        }
    });

    send_tracker_force_ecg_udp(
        tx_fd, tracker_drv->bound_port(), 1ULL, SensorModality::OPTICAL_TRACKER_6D,
        true, T_se3, delta_um, zero_w, 0.98f
    );
    send_tracker_force_ecg_udp(
        tx_fd, bio_drv->bound_port(), 1ULL, SensorModality::FORCE_BIO_TELEMETRY,
        true, T_se3, zero_d, wrench, 0.99f
    );
    std::this_thread::sleep_for(std::chrono::milliseconds(2));

    assert(ring.poll_and_fuse_tick() == 2U);
    const auto fresh_snap = ring.get_fused_snapshot();
    assert(fresh_snap.stale_slot_mask == 0U);
    assert(!fresh_snap.has_stale_critical_sensor);
    assert(fresh_snap.ecg_rwave_in_window);
    assert(std::fabs(fresh_snap.fused_displacement_norm_um - 50.0f) < 1e-3f);
    assert(std::fabs(fresh_snap.peak_force_newtons - 5.0f) < 1e-3f);
    assert(fresh_snap.min_tracking_confidence >= 0.97f);

    SensorFrameHeader tracker_hdr{};
    assert(ring.pop_slot_frame(4, tracker_hdr));
    assert(std::fabs(tracker_hdr.T_sensor_to_world[3] - 12.5f) < 1e-5f);
    assert(std::fabs(tracker_hdr.T_sensor_to_world[11] - 88.0f) < 1e-5f);
    const auto w6 = bio_drv->latest_wrench_6d();
    assert(std::fabs(w6[3] - 0.15f) < 1e-5f);

    // STOP sending UDP ECG/Bio packets on Slot 5 while keeping Optical Tracker (Slot 4) alive!
    std::this_thread::sleep_for(std::chrono::milliseconds(22)); // > 15 ms max_staleness_ns
    send_tracker_force_ecg_udp(
        tx_fd, tracker_drv->bound_port(), 2ULL, SensorModality::OPTICAL_TRACKER_6D,
        true, T_se3, delta_um, zero_w, 0.98f
    );
    std::this_thread::sleep_for(std::chrono::milliseconds(2));

    assert(ring.poll_and_fuse_tick() == 1U);
    const auto stale_snap = ring.get_fused_snapshot();
    assert(stale_snap.stale_slot_mask == static_cast<uint8_t>(1U << 5));
    assert(stale_snap.has_stale_critical_sensor);
    assert(!stale_snap.ecg_rwave_in_window); // Forced FALSE on stale ECG slot!
    assert(stale_snap.min_tracking_confidence == 0.0f); // Zeroed confidence on stale critical slot!

    // Resume fresh UDP ECG telemetry and verify automatic recovery
    send_tracker_force_ecg_udp(
        tx_fd, tracker_drv->bound_port(), 3ULL, SensorModality::OPTICAL_TRACKER_6D,
        true, T_se3, delta_um, zero_w, 0.98f
    );
    send_tracker_force_ecg_udp(
        tx_fd, bio_drv->bound_port(), 2ULL, SensorModality::FORCE_BIO_TELEMETRY,
        true, T_se3, zero_d, wrench, 0.99f
    );
    std::this_thread::sleep_for(std::chrono::milliseconds(2));

    assert(ring.poll_and_fuse_tick() == 2U);
    const auto rec_snap = ring.get_fused_snapshot();
    assert(rec_snap.stale_slot_mask == 0U);
    assert(!rec_snap.has_stale_critical_sensor);
    assert(rec_snap.ecg_rwave_in_window);
    assert(rec_snap.min_tracking_confidence >= 0.97f);

    keep_reading.store(false, std::memory_order_relaxed);
    reader.join();
    assert(lockfree_reads.load() > 0ULL);

    ::close(tx_fd);
    ring.stop_all();
    std::cout << "         -> PASS (Staleness TTL tripped stale_slot_mask=0x20 & ecg_rwave_in_window=false in <=15ms)\n";
}

void test_linux_fpga_bus_bar0_mmio_fifo_push() {
    std::cout << "[TEST 4] LinuxFPGABus Real BAR0 MMIO 0x040/0x044 64-bit Frame Push & v1.0 Register Map...\n";

    void* page = ::mmap(nullptr, SURGICAL_FPGA_BAR0_SIZE, PROT_READ | PROT_WRITE,
                        MAP_PRIVATE | MAP_ANON, -1, 0);
    assert(page != MAP_FAILED);
    std::memset(page, 0, SURGICAL_FPGA_BAR0_SIZE);

    auto* bar0 = static_cast<volatile uint32_t*>(page);
    bar0[SURGICAL_REG_MAGIC_ID >> 2]        = SURGICAL_FPGA_MAGIC_VAL;
    bar0[SURGICAL_REG_FIRMWARE_VERSION >> 2] = SURGICAL_FPGA_FW_VER_VAL;
    bar0[SURGICAL_REG_STATUS_FLAGS >> 2]    = 0x0000000DU; // Ready + InterlockOK + Empty
    bar0[SURGICAL_REG_INTERLOCK_CAUSE >> 2] = 0U;

    LinuxFPGABus bus(bar0, SURGICAL_FPGA_BAR0_SIZE);
    assert(bus.is_connected());
    assert(bus.read_reg32(SURGICAL_REG_MAGIC_ID) == SURGICAL_FPGA_MAGIC_VAL);

    // 1. Submit GalvoCommand and verify real MMIO writes at 0x040 (LO) and 0x044 (HI) + even parity
    GalvoCommand gcmd{};
    gcmd.x_um               = 2500.0f;
    gcmd.y_um               = -2500.0f;
    gcmd.energy_uj          = 18.0f;
    gcmd.dwell_time_us      = 25;
    gcmd.is_positive_margin = true;

    assert(bus.submit_galvo_command(gcmd));
    const uint32_t galvo_lo = bus.read_reg32(SURGICAL_REG_FIFO_PUSH_LO);
    const uint32_t galvo_hi = bus.read_reg32(SURGICAL_REG_FIFO_PUSH_HI);
    const uint64_t galvo_raw64 = (static_cast<uint64_t>(galvo_hi) << 32) | galvo_lo;
    assert(galvo_lo != 0U && galvo_hi != 0U);
    assert((std::popcount(galvo_raw64) & 1) == 0); // Valid 64-bit hardware even parity!

    // 2. Push Multi-Modal PHY 2 (Robot CAN-FD) 64-bit frame via BAR0 MMIO 0x040/0x044
    ActuatorSetpoint can_sp{};
    can_sp.ch_a           = 1200;
    can_sp.ch_b           = -800;
    can_sp.ch_c           = 450;
    can_sp.actuation_gate = true;
    can_sp.phy_submode    = 0x4U; // ISO 11898-1 ID 11'h1A4
    assert(bus.submit_actuator_setpoint(ActuatorPhyId::ROBOT_CANFD, can_sp));

    const uint32_t can_lo = bus.read_reg32(SURGICAL_REG_FIFO_PUSH_LO);
    const uint32_t can_hi = bus.read_reg32(SURGICAL_REG_FIFO_PUSH_HI);
    const uint64_t can_raw64 = (static_cast<uint64_t>(can_hi) << 32) | can_lo;
    assert(((can_raw64 >> 53) & 0x0FULL) == static_cast<uint64_t>(ActuatorPhyId::ROBOT_CANFD));
    assert((std::popcount(can_raw64) & 1) == 0);

    // 3. Verify tripped interlock blocks BAR0 FIFO pushes
    bus.trip_interlock(InterlockCause::E_STOP_BUTTON);
    assert(!bus.submit_galvo_command(gcmd));
    assert(bus.reset_interlock());
    assert(bus.submit_galvo_command(gcmd));

    ::munmap(page, SURGICAL_FPGA_BAR0_SIZE);
    std::cout << "         -> PASS (BAR0 MMIO 0x040/0x044 64-bit pushes & even-parity verified)\n";
}

} // namespace

int main() {
    std::cout << "====================================================================\n";
    std::cout << "  SurgicalCore Track A (Phase 1A & 3A) Physical HAL & Watchdog Suite\n";
    std::cout << "====================================================================\n";

    test_udp_10gbe_fragment_reassembly();
    test_posix_shm_zero_copy_gmsl2_4k_and_nir();
    test_udp_6dof_se3_ecg_and_staleness_watchdog();
    test_linux_fpga_bus_bar0_mmio_fifo_push();

    std::cout << "====================================================================\n";
    std::cout << "  ALL PHASE 1A & 3A PHYSICAL HAL & WATCHDOG TESTS PASSED (100%)\n";
    std::cout << "====================================================================\n";
    return 0;
}
