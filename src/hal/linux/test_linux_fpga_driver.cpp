#include "linux_fpga_bus.hpp"
#include "../linux_driver/surgical_fpga_uapi.h"
#include <iostream>
#include <cassert>
#include <chrono>

using namespace SurgicalCore::HAL;

int main() {
    std::cout << "============================================================" << std::endl;
    std::cout << "  SurgicalCore Linux Kernel Character Device Driver Test Suite " << std::endl;
    std::cout << "  Target: /dev/surgical_fpga0 (Kernel 6.8 ARM64)          " << std::endl;
    std::cout << "============================================================" << std::endl;

    LinuxFPGABus bus("/dev/surgical_fpga0");
    if (!bus.is_connected()) {
        std::cerr << "[FAIL] Could not connect to /dev/surgical_fpga0!" << std::endl;
        return 1;
    }
    std::cout << "[PASS] Successfully opened and mmap-attached to /dev/surgical_fpga0" << std::endl;

    // Test 1: Verify Hardware Magic ID and Firmware Version via zero-copy mmap
    uint32_t magic = bus.read_reg32(SURGICAL_REG_MAGIC_ID);
    std::cout << "[INFO] FPGA BAR0 Magic ID: 0x" << std::hex << magic << std::dec << std::endl;
    assert(magic == SURGICAL_FPGA_MAGIC_VAL);
    std::cout << "[PASS] Magic ID verified ('SCOR' = 0x53434F52)" << std::endl;

    uint32_t fw_ver = bus.read_reg32(SURGICAL_REG_FIRMWARE_VERSION);
    std::cout << "[INFO] Firmware Version: 0x" << std::hex << fw_ver << std::dec << std::endl;
    assert(fw_ver == SURGICAL_FPGA_FW_VER_VAL);
    std::cout << "[PASS] Firmware version verified (v1.0.0)" << std::endl;

    // Test 2: Watchdog Feed via atomic ioctl
    uint64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    bus.feed_watchdog(now_ns);
    uint32_t reg_heartbeat = bus.read_reg32(SURGICAL_REG_WATCHDOG_HEARTBEAT);
    assert(reg_heartbeat == (uint32_t)(now_ns & 0xFFFFFFFF));
    std::cout << "[PASS] Watchdog heartbeat successfully written to BAR0 via ioctl" << std::endl;

    // Test 3: Emergency Stop Interlock Trip via ioctl and poll() IRQ notification
    std::cout << "[INFO] Triggering physical E-Stop interlock..." << std::endl;
    bus.trip_interlock(InterlockCause::E_STOP_BUTTON);

    // Wait for the kernel driver to signal interrupt
    int irq_event = bus.wait_interrupt_ms(500);
    std::cout << "[INFO] Kernel interrupt caught! Event code: " << irq_event << std::endl;
    assert((irq_event & static_cast<int>(InterlockCause::E_STOP_BUTTON)) != 0);
    std::cout << "[PASS] poll() caught kernel interrupt from E-Stop trip" << std::endl;

    InterlockStatus status = bus.get_interlock_status();
    assert(status.shutter_state == ShutterState::FAULT_TRIPPED);
    assert(status.active_fault == InterlockCause::E_STOP_BUTTON);
    assert(!status.is_cleared);
    std::cout << "[PASS] Driver status confirms FAULT_TRIPPED and E_STOP_BUTTON active" << std::endl;

    // Test 4: Reset Interlock via ioctl
    std::cout << "[INFO] Resetting interlock..." << std::endl;
    bool reset_ok = bus.reset_interlock();
    assert(reset_ok);

    status = bus.get_interlock_status();
    assert(status.shutter_state == ShutterState::DROPPED_SAFE);
    assert(status.active_fault == InterlockCause::NONE);
    assert(status.is_cleared);
    std::cout << "[PASS] Interlock cleanly reset to DROPPED_SAFE and is_cleared=true" << std::endl;

    // Test 5: Galvo Command FIFO Queue
    GalvoCommand cmd1{100.0f, 200.0f, 50.0f, 1.8f, 15, true};
    GalvoCommand cmd2{150.0f, 250.0f, 50.0f, 1.8f, 15, true};
    bus.submit_galvo_command(cmd1);
    bus.submit_galvo_command(cmd2);
    assert(bus.get_galvo_queue_depth() == 2);
    assert(bus.read_reg32(SURGICAL_REG_GALVO_QUEUE_HEAD) == 2);
    std::cout << "[PASS] Galvo command FIFO queue depth and BAR0 head register updated" << std::endl;

    bus.flush_galvo_queue();
    assert(bus.get_galvo_queue_depth() == 0);
    assert(bus.read_reg32(SURGICAL_REG_GALVO_QUEUE_HEAD) == 0);
    std::cout << "[PASS] Galvo command queue flushed successfully" << std::endl;

    // Test 6: SC-200 REV 2.2 PCIe Gen2 link contract (5.0 GT/s, x1/x2/x4; never requires faster)
    PcieLinkInfo link = bus.get_pcie_link_info();
    std::cout << "[INFO] PCIe link (" << link.source << "): " << link.speed_gts << " GT/s x" << link.width
              << " (expected 5.0 GT/s x" << link.expected_width << ")"
              << (link.emulated ? " [emulated]" : "") << std::endl;
    assert(link.valid);
    assert(link.gen2_ok);
    assert(!link.degraded || link.override_allowed);
    std::cout << "[PASS] PCIe link meets Gen2 5.0 GT/s contract" << std::endl;

    // Test 7: 57-bit DNA_PORT silicon identity (BAR0 0x08C / 0x090)
    const uint64_t dna = bus.get_silicon_dna();
    std::cout << "[INFO] Silicon DNA: 0x" << std::hex << dna << std::dec
              << (bus.silicon_dna_valid() ? " (valid)" : " (INVALID)") << std::endl;
    assert(bus.silicon_dna_valid());
    assert((dna & ~SURGICAL_DNA_57_MASK) == 0ULL);
    if (link.emulated) {
        assert(dna == SURGICAL_DNA_SIMULATION_57);
    }
    std::cout << "[PASS] Silicon DNA valid (cross-check against Vivado HW Manager on Iron Bird)" << std::endl;

    std::cout << "============================================================" << std::endl;
    std::cout << "  >>> ALL 7 LINUX KERNEL DRIVER TESTS PASSED 100% <<<       " << std::endl;
    std::cout << "============================================================" << std::endl;
    return 0;
}
