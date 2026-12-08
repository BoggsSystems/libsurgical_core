#include "linux_fpga_bus.hpp"
#include "galvo_frame_packer.hpp"
#include "../linux_driver/surgical_fpga_uapi.h"

#include <algorithm>
#include <bit>
#include <cstring>
#include <iostream>

#ifdef __linux__
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace SurgicalCore::HAL {

LinuxFPGABus::LinuxFPGABus(const std::string& dev_node)
    : dev_path_(dev_node), bar0_size_(SURGICAL_FPGA_BAR0_SIZE) {
#ifdef __linux__
    fd_ = open(dev_path_.c_str(), O_RDWR | O_SYNC);
    if (fd_ < 0) {
        std::cerr << "[LinuxFPGABus] Warning: Cannot open " << dev_path_
                  << ": " << strerror(errno) << std::endl;
        return;
    }

    void* mapped = mmap(nullptr, bar0_size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (mapped == MAP_FAILED) {
        std::cerr << "[LinuxFPGABus] Error: BAR0 mmap failed: " << strerror(errno) << std::endl;
        close(fd_);
        fd_ = -1;
        return;
    }

    bar0_mmap_ = static_cast<volatile uint32_t*>(mapped);
    owns_mmap_ = true;
#else
    (void)dev_path_;
    (void)fd_;
    (void)owns_mmap_;
#endif
}

LinuxFPGABus::LinuxFPGABus(volatile uint32_t* external_bar0_mmio, size_t bar0_bytes)
    : bar0_mmap_(external_bar0_mmio),
      bar0_size_(bar0_bytes),
      owns_mmap_(false) {}

LinuxFPGABus::~LinuxFPGABus() {
#ifdef __linux__
    if (owns_mmap_ && bar0_mmap_ && bar0_mmap_ != MAP_FAILED) {
        munmap(const_cast<uint32_t*>(bar0_mmap_), bar0_size_);
    }
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
#endif
    bar0_mmap_ = nullptr;
}

uint32_t LinuxFPGABus::read_reg32(uint32_t offset) {
    if (!bar0_mmap_ || (offset & 0x3U) != 0U || offset + 4 > bar0_size_) {
        return 0xFFFFFFFFU;
    }
    const uint32_t val = bar0_mmap_[offset >> 2];
    std::atomic_thread_fence(std::memory_order_acquire);
    return val;
}

void LinuxFPGABus::write_reg32(uint32_t offset, uint32_t value) {
    if (!bar0_mmap_ || (offset & 0x3U) != 0U || offset + 4 > bar0_size_) {
        return;
    }
    std::atomic_thread_fence(std::memory_order_release);
    bar0_mmap_[offset >> 2] = value;
    std::atomic_thread_fence(std::memory_order_seq_cst);
}

bool LinuxFPGABus::is_bar0_interlock_clear_unlocked() const noexcept {
    if (!bar0_mmap_) {
        return false;
    }
    const uint32_t flags = bar0_mmap_[SURGICAL_REG_STATUS_FLAGS >> 2];
    const uint32_t cause = bar0_mmap_[SURGICAL_REG_INTERLOCK_CAUSE >> 2];
    std::atomic_thread_fence(std::memory_order_acquire);
    return ((flags & 0x04U) != 0U) && (cause == 0U);
}

bool LinuxFPGABus::push_actuator_frame64(uint64_t packed_frame64) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (!is_bar0_interlock_clear_unlocked()) {
        return false;
    }

    const uint32_t lo = static_cast<uint32_t>(packed_frame64 & 0xFFFFFFFFULL);
    const uint32_t hi = static_cast<uint32_t>((packed_frame64 >> 32) & 0xFFFFFFFFULL);

    // Real PCIe BAR0 MMIO 64-bit FIFO commit: 0x040 (LO) followed strictly by 0x044 (HI)
    write_reg32(SURGICAL_REG_FIFO_PUSH_LO, lo);
    write_reg32(SURGICAL_REG_FIFO_PUSH_HI, hi);
    executed_commands_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

bool LinuxFPGABus::submit_actuator_setpoint(ActuatorPhyId phy, const ActuatorSetpoint& setpoint) {
    const uint8_t seq = static_cast<uint8_t>(rolling_seq_.fetch_add(1, std::memory_order_relaxed) & 0x3FU);
    const PackedActuatorFrame frame = ActuatorFramePacker::pack(
        phy,
        seq,
        setpoint.ch_a,
        setpoint.ch_b,
        setpoint.ch_c,
        setpoint.actuation_gate,
        setpoint.is_positive_margin,
        setpoint.phy_submode
    );
    return push_actuator_frame64(frame.raw);
}

bool LinuxFPGABus::submit_galvo_command(const GalvoCommand& cmd) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (bar0_mmap_ && !is_bar0_interlock_clear_unlocked()) {
        return false;
    }

    const auto frames = GalvoFramePacker::expand_to_20khz(cmd);
    for (const auto& f : frames) {
        const uint8_t seq = static_cast<uint8_t>(rolling_seq_.fetch_add(1, std::memory_order_relaxed) & 0x3FU);
        const uint64_t body =
            (f.raw & 0x001FFFFFFFFFFFFFULL) |
            (static_cast<uint64_t>(ActuatorPhyId::XY2_100) << 53) |
            (static_cast<uint64_t>(seq) << 57);
        const uint64_t even_parity = static_cast<uint64_t>(std::popcount(body) & 1);
        const uint64_t raw64 = (even_parity << 63) | body;

        write_reg32(SURGICAL_REG_FIFO_PUSH_LO, static_cast<uint32_t>(raw64 & 0xFFFFFFFFULL));
        write_reg32(SURGICAL_REG_FIFO_PUSH_HI, static_cast<uint32_t>((raw64 >> 32) & 0xFFFFFFFFULL));
    }

    galvo_queue_.push(cmd);
    executed_commands_.fetch_add(1, std::memory_order_relaxed);

    // Keep software shadow head synced when backed by a passive RAM emulation page
    if (bar0_mmap_ && bar0_mmap_[SURGICAL_REG_FIFO_DEPTH >> 2] == 0U) {
        write_reg32(SURGICAL_REG_GALVO_QUEUE_HEAD, static_cast<uint32_t>(galvo_queue_.size()));
    }
    return true;
}

bool LinuxFPGABus::submit_galvo_burst(const std::vector<GalvoCommand>& cmds) {
    if (cmds.empty()) {
        return true;
    }

    // Fast path: direct zero-syscall PCIe BAR0 MMIO posted writes to 0x040 / 0x044
    if (bar0_mmap_) {
        for (const auto& cmd : cmds) {
            if (!submit_galvo_command(cmd)) {
                return false;
            }
        }
        return true;
    }

#ifdef __linux__
    if (fd_ >= 0) {
        size_t offset = 0;
        while (offset < cmds.size()) {
            struct surgical_galvo_burst burst{};
            const size_t chunk_size = std::min(cmds.size() - offset, size_t(256));
            burst.count = static_cast<uint32_t>(chunk_size);
            for (size_t i = 0; i < chunk_size; ++i) {
                const auto& src = cmds[offset + i];
                auto& dst = burst.commands[i];
                dst.x_counts = static_cast<int16_t>(std::clamp(src.x_um * 3.2768f, -32768.0f, 32767.0f));
                dst.y_counts = static_cast<int16_t>(std::clamp(src.y_um * 3.2768f, -32768.0f, 32767.0f));
                dst.dwell_time_us = src.dwell_time_us;
                dst.laser_gate = src.is_positive_margin ? 1 : 0;
                dst.flags = src.is_positive_margin ? 1 : 0;
            }
            if (ioctl(fd_, SURGICAL_IOC_SUBMIT_GALVO_BURST, &burst) != 0) {
                return false;
            }
            offset += chunk_size;
        }
        return true;
    }
#endif
    return false;
}

uint32_t LinuxFPGABus::get_galvo_queue_depth() const {
    if (bar0_mmap_) {
        const uint32_t hw_depth = bar0_mmap_[SURGICAL_REG_FIFO_DEPTH >> 2];
        if (hw_depth > 0U && hw_depth != 0xFFFFFFFFU) {
            return hw_depth;
        }
    }
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return static_cast<uint32_t>(galvo_queue_.size());
}

void LinuxFPGABus::flush_galvo_queue() {
#ifdef __linux__
    if (fd_ >= 0) {
        (void)ioctl(fd_, SURGICAL_IOC_CLEAR_GALVO_QUEUE);
    }
#endif
    std::lock_guard<std::mutex> lock(queue_mutex_);
    std::queue<GalvoCommand> empty;
    std::swap(galvo_queue_, empty);
    write_reg32(SURGICAL_REG_FIFO_CTRL, 0x01U);
    if (bar0_mmap_ && bar0_mmap_[SURGICAL_REG_FIFO_DEPTH >> 2] == 0U) {
        write_reg32(SURGICAL_REG_GALVO_QUEUE_HEAD, 0U);
        write_reg32(SURGICAL_REG_GALVO_QUEUE_TAIL, 0U);
    }
}

CraterTelemetry LinuxFPGABus::get_crater_telemetry() {
    CraterTelemetry telem{};
#ifdef __linux__
    if (fd_ >= 0) {
        struct surgical_crater_telemetry drv_telem{};
        if (ioctl(fd_, SURGICAL_IOC_GET_CRATER_TELEMETRY, &drv_telem) == 0) {
            telem.crater_depth_um = drv_telem.crater_depth_um;
            telem.energy_delivered_uj = drv_telem.energy_delivered_uj;
            telem.vaporized_voxels = drv_telem.vaporized_voxels;
            telem.executed_commands = drv_telem.executed_commands;
            telem.queue_depth = drv_telem.queue_depth;
            return telem;
        }
    }
#endif

    telem.crater_depth_um = read_reg32(SURGICAL_REG_CRATER_DEPTH_UM);
    telem.energy_delivered_uj = read_reg32(SURGICAL_REG_ENERGY_DELIVERED_UJ);
    telem.vaporized_voxels = read_reg32(SURGICAL_REG_VAPORIZED_VOXELS);
    telem.executed_commands = executed_commands_.load(std::memory_order_relaxed);
    telem.queue_depth = get_galvo_queue_depth();
    return telem;
}

void LinuxFPGABus::feed_watchdog(uint64_t timestamp_ns) {
#ifdef __linux__
    if (fd_ >= 0) {
        (void)ioctl(fd_, SURGICAL_IOC_FEED_WATCHDOG, &timestamp_ns);
    }
#endif
    write_reg32(SURGICAL_REG_WATCHDOG_HEARTBEAT, static_cast<uint32_t>(timestamp_ns & 0xFFFFFFFFULL));
}

InterlockStatus LinuxFPGABus::get_interlock_status() {
    InterlockStatus status{};
#ifdef __linux__
    if (fd_ >= 0) {
        struct surgical_driver_status drv_status{};
        if (ioctl(fd_, SURGICAL_IOC_GET_STATUS, &drv_status) == 0) {
            status.is_cleared = (drv_status.is_cleared != 0);
            status.shutter_state = static_cast<ShutterState>(drv_status.shutter_state);
            status.active_fault = static_cast<InterlockCause>(drv_status.active_fault);
            status.last_heartbeat_timestamp_ns = drv_status.last_heartbeat_timestamp_ns;
            status.queue_pending_commands = drv_status.queue_pending_commands;
            return status;
        }
    }
#endif

    const uint32_t shutter = read_reg32(SURGICAL_REG_SHUTTER_STATE);
    const uint32_t aom = read_reg32(SURGICAL_REG_AOM_RF_STATE);
    const uint32_t cause = read_reg32(SURGICAL_REG_INTERLOCK_CAUSE);
    const uint32_t flags = read_reg32(SURGICAL_REG_STATUS_FLAGS);

    status.is_cleared = ((flags & 0x04U) != 0U && cause == 0U);
    status.aom_state = static_cast<AomGateState>(aom <= 2U ? aom : 0U);
    status.shutter_state = static_cast<ShutterState>(shutter);
    status.active_fault = static_cast<InterlockCause>(cause);
    status.queue_pending_commands = get_galvo_queue_depth();
    return status;
}

void LinuxFPGABus::trip_interlock(InterlockCause cause) {
#ifdef __linux__
    if (fd_ >= 0) {
        uint32_t raw_cause = static_cast<uint32_t>(cause);
        (void)ioctl(fd_, SURGICAL_IOC_TRIGGER_ESTOP, &raw_cause);
        return;
    }
#endif
    write_reg32(SURGICAL_REG_SHUTTER_STATE, static_cast<uint32_t>(ShutterState::FAULT_TRIPPED));
    write_reg32(SURGICAL_REG_INTERLOCK_CAUSE, static_cast<uint32_t>(cause));
    write_reg32(SURGICAL_REG_STATUS_FLAGS, read_reg32(SURGICAL_REG_STATUS_FLAGS) & ~0x04U);
}

bool LinuxFPGABus::reset_interlock() {
#ifdef __linux__
    if (fd_ >= 0) {
        return ioctl(fd_, SURGICAL_IOC_RESET_INTERLOCK) == 0;
    }
#endif
    write_reg32(SURGICAL_REG_MOTION_DISPLACEMENT_UM, 0U);
    write_reg32(SURGICAL_REG_SYSTEM_CONTROL, read_reg32(SURGICAL_REG_SYSTEM_CONTROL) | 0x04U);
    write_reg32(SURGICAL_REG_SHUTTER_STATE, static_cast<uint32_t>(ShutterState::DROPPED_SAFE));
    write_reg32(SURGICAL_REG_INTERLOCK_CAUSE, 0U);
    write_reg32(SURGICAL_REG_STATUS_FLAGS, (read_reg32(SURGICAL_REG_STATUS_FLAGS) & 0x1FU) | 0x05U);
    return true;
}

int LinuxFPGABus::wait_interrupt_ms(int timeout_ms) {
#ifdef __linux__
    if (fd_ < 0) {
        return -1;
    }
    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int ret = poll(&pfd, 1, timeout_ms);
    if (ret > 0 && (pfd.revents & POLLIN)) {
        uint32_t event = 0;
        if (read(fd_, &event, sizeof(event)) > 0) {
            return static_cast<int>(event);
        }
    }
    return ret;
#else
    (void)timeout_ms;
    return 0;
#endif
}

} // namespace SurgicalCore::HAL
