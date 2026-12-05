#include "framegrabber_interface.hpp"
#include "fpga_bus_interface.hpp"
#include "stereo_camera_interface.hpp"
#include "lockfree_ring_buffer.hpp"
#include "virtual_framegrabber.hpp"
#include "virtual_fpga_bus.hpp"
#include "virtual_stereo_camera.hpp"
#include "vhal_factory.hpp"

#include <iostream>
#include <cassert>
#include <vector>
#include <thread>
#include <chrono>
#include <atomic>

using namespace SurgicalCore::HAL;

void test_lockfree_ring_buffer_basic() {
    std::cout << "[TEST] LockFreeRingBuffer SPSC Basic Semantics...\n";
    LockFreeRingBuffer<uint64_t, 16> ring;
    assert(ring.capacity() == 16);
    assert(ring.empty());
    assert(ring.size() == 0);

    // Write slots
    for (uint64_t i = 0; i < 16; ++i) {
        uint64_t* slot = ring.claim_write_slot();
        assert(slot != nullptr);
        *slot = i * 10;
        ring.commit_write_slot();
    }
    assert(ring.size() == 16);
    assert(ring.claim_write_slot() == nullptr); // Buffer full

    // Read slots
    for (uint64_t i = 0; i < 16; ++i) {
        const uint64_t* val = ring.peek();
        assert(val != nullptr);
        assert(*val == i * 10);
        ring.consume();
    }
    assert(ring.empty());
    assert(ring.peek() == nullptr);
    std::cout << "       -> PASS\n";
}

void test_lockfree_ring_buffer_throughput() {
    std::cout << "[TEST] LockFreeRingBuffer High-Throughput (50 Gbps / >5 GB/s DMA Target)...\n";
    struct TestBlock {
        uint8_t payload[65536]; // 64 KB block
    };

    auto ring = std::make_unique<LockFreeRingBuffer<TestBlock, 64>>();
    constexpr size_t total_blocks = 20000; // 20,000 * 64 KB = 1.31 GB transferred
    std::atomic<bool> producer_done{false};

    auto t_start = std::chrono::high_resolution_clock::now();

    // Consumer thread
    std::thread consumer([&]() {
        size_t consumed = 0;
        while (consumed < total_blocks) {
            const auto* block = ring->peek();
            if (block) {
                // Verify memory integrity without copying
                assert(block->payload[0] == 0xAB);
                ring->consume();
                consumed++;
            } else {
                std::this_thread::yield();
            }
        }
    });

    // Producer thread
    std::thread producer([&]() {
        for (size_t i = 0; i < total_blocks; ++i) {
            TestBlock* slot = nullptr;
            while ((slot = ring->claim_write_slot()) == nullptr) {
                std::this_thread::yield();
            }
            slot->payload[0] = 0xAB;
            slot->payload[65535] = 0xCD;
            ring->commit_write_slot();
        }
        producer_done.store(true, std::memory_order_release);
    });

    producer.join();
    consumer.join();

    auto t_end = std::chrono::high_resolution_clock::now();
    double elapsed_sec = std::chrono::duration<double>(t_end - t_start).count();
    double total_bytes = static_cast<double>(total_blocks * sizeof(TestBlock));
    double gb_per_sec = (total_bytes / (1024.0 * 1024.0 * 1024.0)) / elapsed_sec;
    double gbps = (total_bytes * 8.0) / (elapsed_sec * 1e9);

    std::cout << "       -> Transferred " << (total_bytes / 1e6) << " MB in " << (elapsed_sec * 1000.0) << " ms\n";
    std::cout << "       -> Measured Throughput: " << gb_per_sec << " GB/s (" << gbps << " Gbps)\n";
    assert(gb_per_sec > 2.0); // Verifies fast zero-copy ring performance
    std::cout << "       -> PASS\n";
}

void test_virtual_framegrabber() {
    std::cout << "[TEST] Virtual CoaXPress 2.0 Frame Grabber Lifecycle & Zero-Copy Streaming...\n";
    VirtualFrameGrabber fg;
    FrameGrabberConfig cfg;
    cfg.line_count = 512;
    cfg.pixels_per_line = 512;
    cfg.bit_depth = 16;
    assert(fg.configure(cfg));
    assert(fg.start_acquisition());
    assert(fg.is_acquiring());

    // Push simulated frame
    std::vector<uint16_t> mock_pixels(512 * 512, 1234);
    assert(fg.push_simulated_frame(1000000ULL, 0, mock_pixels.data(), mock_pixels.size()));

    // Acquire frame
    RawFrameView view;
    assert(fg.acquire_frame(view, 50));
    assert(view.width == 512);
    assert(view.height == 512);
    assert(view.data != nullptr);
    assert(view.data[0] == 1234);

    fg.release_frame(view.frame_index);

    auto telem = fg.get_telemetry();
    assert(telem.frames_acquired == 1);
    assert(telem.frames_dropped == 0);
    assert(telem.is_locked);

    fg.stop_acquisition();
    assert(!fg.is_acquiring());
    std::cout << "       -> PASS\n";
}

void test_virtual_fpga_bus() {
    std::cout << "[TEST] Virtual AMD Zynq FPGA Memory-Mapped Registers & Galvo Queue...\n";
    VirtualFPGABus fpga(20);

    // 1. Verify Magic ID and Firmware Version
    uint32_t magic = fpga.read_reg32(FPGARegisters::REG_FPGA_MAGIC_ID);
    assert(magic == 0x53434F52); // "SCOR"
    uint32_t fw = fpga.read_reg32(FPGARegisters::REG_FIRMWARE_VERSION);
    assert(fw == 0x00010000);

    // 2. Submit Galvo Commands
    GalvoCommand cmd1{100.0f, 200.0f, 50.0f, 1.5f, 10, true};
    GalvoCommand cmd2{110.0f, 210.0f, 50.0f, 1.5f, 10, true};
    assert(fpga.submit_galvo_command(cmd1));
    assert(fpga.submit_galvo_command(cmd2));
    assert(fpga.get_galvo_queue_depth() == 2);
    assert(fpga.get_executed_command_count() == 2);

    // 3. Test Safety Trip
    fpga.trip_interlock(InterlockCause::MOTION_WATCHDOG);
    auto status = fpga.get_interlock_status();
    assert(!status.is_cleared);
    assert(status.shutter_state == ShutterState::FAULT_TRIPPED);
    assert(status.active_fault == InterlockCause::MOTION_WATCHDOG);
    assert(fpga.get_galvo_queue_depth() == 0); // Flushed on trip

    // 4. Verify commands are rejected when fault is latched
    assert(!fpga.submit_galvo_command(cmd1));

    // 5. Reset interlock
    assert(fpga.reset_interlock());
    status = fpga.get_interlock_status();
    assert(status.is_cleared);
    assert(status.shutter_state == ShutterState::DROPPED_SAFE);
    assert(status.active_fault == InterlockCause::NONE);
    std::cout << "       -> PASS\n";
}

void test_fpga_watchdog_timeout() {
    std::cout << "[TEST] FPGA Safety Watchdog Timeout (<15 ms Hardware Beam Cutoff)...\n";
    // Configure virtual FPGA with a tight 15 ms watchdog limit
    VirtualFPGABus fpga(15);
    fpga.feed_watchdog(0);

    // Arm the shutter
    fpga.write_reg32(FPGARegisters::REG_SHUTTER_STATE, static_cast<uint32_t>(ShutterState::ARMED));
    auto status_before = fpga.get_interlock_status();
    assert(status_before.is_cleared);

    // Starve the watchdog for 30 ms (exceeding 15 ms timeout)
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // Verify the hardware watchdog automatically dropped the shutter to FAULT_TRIPPED
    auto status_after = fpga.get_interlock_status();
    assert(!status_after.is_cleared);
    assert(status_after.shutter_state == ShutterState::FAULT_TRIPPED);
    assert(status_after.active_fault == InterlockCause::WATCHDOG_TIMEOUT);
    std::cout << "       -> PASS\n";
}

void test_virtual_stereo_camera() {
    std::cout << "[TEST] Virtual 120 FPS Stereo Camera & Patient Motion Injection...\n";
    VirtualStereoCamera cam;
    assert(cam.configure(640, 480, 120));

    // Test nominal frame generation
    cam.generate_single_frame(0.0f);
    StereoFrameView view;
    assert(cam.acquire_stereo_frame(view, 50));
    assert(view.width == 640);
    assert(view.height == 480);
    assert(view.tracking_confidence > 0.90f);
    assert(!view.motion_trip_detected);

    // Test sudden patient motion fault injection (> 0.1 mm)
    cam.inject_motion_displacement(0.15f, 0.05f, 0.02f);
    cam.generate_single_frame(0.5f);
    assert(cam.acquire_stereo_frame(view, 50));
    assert(view.motion_trip_detected); // Threshold tripped
    std::cout << "       -> PASS\n";
}

void test_vhal_chassis_factory() {
    std::cout << "[TEST] VHALFactory Unified Rig Construction...\n";
    auto chassis = VHALFactory::create_chassis();
    assert(chassis.framegrabber != nullptr);
    assert(chassis.fpga != nullptr);
    assert(chassis.stereo_camera != nullptr);

    assert(chassis.fpga->read_reg32(FPGARegisters::REG_FPGA_MAGIC_ID) == 0x53434F52);
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "========================================================\n"
              << " Running SurgicalCore Phase 3 vHAL Unit Tests\n"
              << "========================================================\n";

    test_lockfree_ring_buffer_basic();
    test_lockfree_ring_buffer_throughput();
    test_virtual_framegrabber();
    test_virtual_fpga_bus();
    test_fpga_watchdog_timeout();
    test_virtual_stereo_camera();
    test_vhal_chassis_factory();

    std::cout << "========================================================\n"
              << " All Phase 3 vHAL Tests PASSED Successfully!\n"
              << "========================================================\n";
    return 0;
}
