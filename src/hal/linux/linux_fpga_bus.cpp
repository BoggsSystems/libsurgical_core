#include "linux_fpga_bus.hpp"
#include "../linux_driver/surgical_fpga_uapi.h"

#include <iostream>
#include <stdexcept>
#include <cstring>
#include <algorithm>

#ifdef __linux__
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <poll.h>
#endif

namespace SurgicalCore::HAL {

LinuxFPGABus::LinuxFPGABus(const std::string& dev_node)
    : dev_path_(dev_node) {
#ifdef __linux__
    fd_ = open(dev_path_.c_str(), O_RDWR | O_SYNC);
    if (fd_ < 0) {
        std::cerr << "[LinuxFPGABus] Warning: Cannot open " << dev_path_ 
                  << ": " << strerror(errno) << std::endl;
        return;
    }

    void* mapped = mmap(nullptr, bar0_size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (mapped == MAP_FAILED) {
        std::cerr << "[LinuxFPGABus] Error: mmap failed: " << strerror(errno) << std::endl;
        close(fd_);
        fd_ = -1;
        return;
    }

    bar0_mmap_ = static_cast<volatile uint32_t*>(mapped);
    std::cout << "[LinuxFPGABus] Successfully attached to " << dev_path_ 
              << " with 64KB BAR0 mmap at " << mapped << std::endl;
#else
    std::cerr << "[LinuxFPGABus] Linux character device driver only available on Linux." << std::endl;
#endif
}

LinuxFPGABus::~LinuxFPGABus() {
#ifdef __linux__
    if (bar0_mmap_ && bar0_mmap_ != MAP_FAILED) {
        munmap(const_cast<uint32_t*>(bar0_mmap_), bar0_size_);
        bar0_mmap_ = nullptr;
    }
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
#endif
}

uint32_t LinuxFPGABus::read_reg32(uint32_t offset) {
    if (!bar0_mmap_ || offset + 4 > bar0_size_) return 0xFFFFFFFF;
    return bar0_mmap_[offset / 4];
}

void LinuxFPGABus::write_reg32(uint32_t offset, uint32_t value) {
    if (!bar0_mmap_ || offset + 4 > bar0_size_) return;
    bar0_mmap_[offset / 4] = value;
}

bool LinuxFPGABus::submit_galvo_command(const GalvoCommand& cmd) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    galvo_queue_.push(cmd);
    write_reg32(SURGICAL_REG_GALVO_QUEUE_HEAD, static_cast<uint32_t>(galvo_queue_.size()));
    executed_commands_++;
    return true;
}

bool LinuxFPGABus::submit_galvo_burst(const std::vector<GalvoCommand>& cmds) {
    if (cmds.empty()) return true;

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
                dst.flags = 0;
            }
            if (ioctl(fd_, SURGICAL_IOC_SUBMIT_GALVO_BURST, &burst) != 0) {
                return false;
            }
            offset += chunk_size;
        }
        return true;
    }
#endif

    std::lock_guard<std::mutex> lock(queue_mutex_);
    for (const auto& cmd : cmds) {
        galvo_queue_.push(cmd);
        executed_commands_++;
    }
    write_reg32(SURGICAL_REG_GALVO_QUEUE_HEAD, static_cast<uint32_t>(galvo_queue_.size()));
    return true;
}

uint32_t LinuxFPGABus::get_galvo_queue_depth() const {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return static_cast<uint32_t>(galvo_queue_.size());
}

void LinuxFPGABus::flush_galvo_queue() {
#ifdef __linux__
    if (fd_ >= 0) {
        ioctl(fd_, SURGICAL_IOC_CLEAR_GALVO_QUEUE);
    }
#endif
    std::lock_guard<std::mutex> lock(queue_mutex_);
    std::queue<GalvoCommand> empty;
    std::swap(galvo_queue_, empty);
    write_reg32(SURGICAL_REG_GALVO_QUEUE_HEAD, 0);
    write_reg32(SURGICAL_REG_GALVO_QUEUE_TAIL, 0);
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
    telem.executed_commands = executed_commands_.load();
    telem.queue_depth = get_galvo_queue_depth();
    return telem;
}

void LinuxFPGABus::feed_watchdog(uint64_t timestamp_ns) {
#ifdef __linux__
    if (fd_ >= 0) {
        ioctl(fd_, SURGICAL_IOC_FEED_WATCHDOG, &timestamp_ns);
    }
#endif
    write_reg32(SURGICAL_REG_WATCHDOG_HEARTBEAT, static_cast<uint32_t>(timestamp_ns & 0xFFFFFFFF));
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
    // Fallback to reading mmap registers directly
    uint32_t shutter = read_reg32(SURGICAL_REG_SHUTTER_STATE);
    uint32_t cause = read_reg32(SURGICAL_REG_INTERLOCK_CAUSE);
    uint32_t flags = read_reg32(SURGICAL_REG_STATUS_FLAGS);

    status.is_cleared = ((flags & 0x4) != 0 && cause == 0);
    status.shutter_state = static_cast<ShutterState>(shutter);
    status.active_fault = static_cast<InterlockCause>(cause);
    status.queue_pending_commands = get_galvo_queue_depth();
    return status;
}

void LinuxFPGABus::trip_interlock(InterlockCause cause) {
#ifdef __linux__
    if (fd_ >= 0) {
        uint32_t raw_cause = static_cast<uint32_t>(cause);
        ioctl(fd_, SURGICAL_IOC_TRIGGER_ESTOP, &raw_cause);
        return;
    }
#endif
    write_reg32(SURGICAL_REG_SHUTTER_STATE, static_cast<uint32_t>(ShutterState::FAULT_TRIPPED));
    write_reg32(SURGICAL_REG_INTERLOCK_CAUSE, static_cast<uint32_t>(cause));
}

bool LinuxFPGABus::reset_interlock() {
#ifdef __linux__
    if (fd_ >= 0) {
        return ioctl(fd_, SURGICAL_IOC_RESET_INTERLOCK) == 0;
    }
#endif
    write_reg32(SURGICAL_REG_SHUTTER_STATE, static_cast<uint32_t>(ShutterState::DROPPED_SAFE));
    write_reg32(SURGICAL_REG_INTERLOCK_CAUSE, 0);
    return true;
}

int LinuxFPGABus::wait_interrupt_ms(int timeout_ms) {
#ifdef __linux__
    if (fd_ < 0) return -1;
    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    int ret = poll(&pfd, 1, timeout_ms);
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
