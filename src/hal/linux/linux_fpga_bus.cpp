#include "linux_fpga_bus.hpp"
#include "galvo_frame_packer.hpp"
#include "../linux_driver/surgical_fpga_uapi.h"

#include <algorithm>
#include <bit>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string_view>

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
    : LinuxFPGABus(dev_node, false) {}

LinuxFPGABus::LinuxFPGABus(const std::string& dev_node, bool allow_degraded_link)
    : dev_path_(dev_node),
      bar0_size_(SURGICAL_FPGA_BAR0_SIZE),
      allow_degraded_link_(allow_degraded_link || env_allows_degraded_link()) {
    open_device();
    if (bar0_mmap_ && !validate_pcie_link()) {
        std::cerr << "[LinuxFPGABus] Error: PCIe link below SC-200 REV 2.2 Gen2 5.0 GT/s contract; "
                  << "refusing to attach (set " << kAllowDegradedLinkEnv
                  << "=1 or allow_degraded_link=true for bench use only)" << std::endl;
        close_device();
    }
}

void LinuxFPGABus::open_device() {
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

void LinuxFPGABus::close_device() noexcept {
#ifdef __linux__
    if (owns_mmap_ && bar0_mmap_ && bar0_mmap_ != MAP_FAILED) {
        munmap(const_cast<uint32_t*>(bar0_mmap_), bar0_size_);
    }
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
#endif
    owns_mmap_ = false;
    bar0_mmap_ = nullptr;
}

LinuxFPGABus::LinuxFPGABus(volatile uint32_t* external_bar0_mmio, size_t bar0_bytes)
    : bar0_mmap_(external_bar0_mmio),
      bar0_size_(bar0_bytes),
      owns_mmap_(false),
      allow_degraded_link_(env_allows_degraded_link()) {}

LinuxFPGABus::~LinuxFPGABus() {
    close_device();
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

// ===========================================================================
// SC-200 REV 2.2 PCIe Gen2 link contract & DNA_PORT silicon identity
// ===========================================================================

bool LinuxFPGABus::env_allows_degraded_link() noexcept {
    const char* v = std::getenv(kAllowDegradedLinkEnv);
    return v != nullptr && (std::strcmp(v, "1") == 0 || std::strcmp(v, "true") == 0 ||
                            std::strcmp(v, "yes") == 0);
}

float LinuxFPGABus::parse_sysfs_link_speed(const std::string& text) noexcept {
    // Accepts "5.0 GT/s PCIe", "5 GT/s", "2.5 GT/s PCIe"; "Unknown" -> 0.0
    const char* begin = text.c_str();
    char* end = nullptr;
    const float v = std::strtof(begin, &end);
    if (end == begin || !(v > 0.0f)) {
        return 0.0f;
    }
    return v;
}

PcieLinkInfo LinuxFPGABus::evaluate_link(float speed_gts, uint32_t width, uint32_t expected_width,
                                         bool allow_degraded) noexcept {
    PcieLinkInfo info{};
    info.speed_gts = speed_gts;
    info.width = width;
    info.expected_width = (expected_width == 1U || expected_width == 2U || expected_width == 4U)
                              ? expected_width
                              : PcieLinkContract::kDefaultLinkWidth;
    info.valid = speed_gts > 0.0f && width > 0U;
    // Small epsilon: sysfs reports "5.0" / "5"; never require anything above 5.0 GT/s.
    info.gen2_ok = speed_gts >= (PcieLinkContract::kExpectedSpeedGts - 0.05f);
    info.degraded = info.valid && (!info.gen2_ok || width < info.expected_width);
    info.override_allowed = allow_degraded;
    return info;
}

PcieLinkInfo LinuxFPGABus::read_sysfs_link_info(const std::string& pci_device_dir, uint32_t expected_width,
                                                bool allow_degraded) {
    std::string speed_text;
    std::string width_text;
    {
        std::ifstream f(pci_device_dir + "/current_link_speed");
        if (f) std::getline(f, speed_text);
    }
    {
        std::ifstream f(pci_device_dir + "/current_link_width");
        if (f) std::getline(f, width_text);
    }
    if (speed_text.empty() || width_text.empty()) {
        return PcieLinkInfo{};
    }
    const uint32_t width = static_cast<uint32_t>(std::strtoul(width_text.c_str(), nullptr, 10));
    PcieLinkInfo info = evaluate_link(parse_sysfs_link_speed(speed_text), width, expected_width, allow_degraded);

    std::string max_speed_text;
    std::string max_width_text;
    {
        std::ifstream f(pci_device_dir + "/max_link_speed");
        if (f) std::getline(f, max_speed_text);
    }
    {
        std::ifstream f(pci_device_dir + "/max_link_width");
        if (f) std::getline(f, max_width_text);
    }
    info.max_speed_gts = parse_sysfs_link_speed(max_speed_text);
    info.max_width = max_width_text.empty()
                         ? 0U
                         : static_cast<uint32_t>(std::strtoul(max_width_text.c_str(), nullptr, 10));
    if (info.valid) {
        info.source = "sysfs";
    }
    return info;
}

PcieLinkInfo LinuxFPGABus::get_pcie_link_info() {
    uint32_t expected = PcieLinkContract::kDefaultLinkWidth;
#ifdef __linux__
    if (fd_ >= 0) {
        struct surgical_fpga_link_info li{};
        if (ioctl(fd_, SURGICAL_IOC_GET_LINK_INFO, &li) == 0) {
            PcieLinkInfo info = evaluate_link(static_cast<float>(li.cur_speed_gts_x10) / 10.0f, li.cur_width,
                                              li.expected_width, allow_degraded_link_);
            info.max_speed_gts = static_cast<float>(li.max_speed_gts_x10) / 10.0f;
            info.max_width = li.max_width;
            info.emulated = li.emulated != 0U;
            info.override_allowed = allow_degraded_link_ || li.override_allowed != 0U;
            // Kernel verdict is authoritative for degradation (e.g. missing PCIe capability).
            info.degraded = info.degraded || li.degraded != 0U;
            info.source = "ioctl";
            return info;
        }
    }

    // Fallback: sysfs (older driver without SURGICAL_IOC_GET_LINK_INFO)
    std::string pci_dir;
    if (const char* bdf = std::getenv(kPciBdfEnv); bdf != nullptr && *bdf != '\0') {
        pci_dir = std::string("/sys/bus/pci/devices/") + bdf;
    } else {
        const std::string_view path(dev_path_);
        const size_t slash = path.find_last_of('/');
        const std::string node(slash == std::string_view::npos ? path : path.substr(slash + 1));
        pci_dir = "/sys/class/surgical_fpga/" + node + "/device";
    }
    return read_sysfs_link_info(pci_dir, expected, allow_degraded_link_);
#else
    PcieLinkInfo info{};
    info.expected_width = expected;
    info.override_allowed = allow_degraded_link_;
    return info;
#endif
}

bool LinuxFPGABus::validate_pcie_link() {
    const PcieLinkInfo info = get_pcie_link_info();
    if (!info.valid) {
        if (fd_ >= 0) {
            std::cerr << "[LinuxFPGABus] Warning: PCIe link state unavailable (no ioctl/sysfs); "
                      << "cannot verify Gen2 5.0 GT/s contract" << std::endl;
        }
        return true;
    }
    if (info.speed_gts > PcieLinkContract::kExpectedSpeedGts + 0.05f) {
        std::cerr << "[LinuxFPGABus] Warning: PCIe link at " << info.speed_gts
                  << " GT/s exceeds the contracted Gen2 5.0 GT/s (Artix-7); continuing" << std::endl;
    }
    if (!info.degraded) {
        return true;
    }
    std::cerr << "[LinuxFPGABus] Warning: DEGRADED PCIe link " << info.speed_gts << " GT/s x" << info.width
              << " (expected 5.0 GT/s x" << info.expected_width << ")" << std::endl;
    if (info.override_allowed) {
        std::cerr << "[LinuxFPGABus] Warning: degraded-link override active (NOT for clinical use)" << std::endl;
        return true;
    }
    return false;
}

uint64_t LinuxFPGABus::get_silicon_dna() {
    if (!bar0_mmap_) {
        return 0ULL;
    }
    const uint32_t lo = read_reg32(FPGARegisters::REG_SILICON_DNA_LO);
    const uint32_t hi = read_reg32(FPGARegisters::REG_SILICON_DNA_HI);
    return SiliconDna::decode(lo, hi);
}

bool LinuxFPGABus::silicon_dna_valid() {
    if (!bar0_mmap_) {
        return false;
    }
    const uint32_t hi = read_reg32(FPGARegisters::REG_SILICON_DNA_HI);
    // [30:25] are reserved-zero: an all-ones read (PCIe completion timeout / surprise removal)
    // must never be mistaken for a valid DNA.
    constexpr uint32_t kReservedMask = 0x7E00'0000U;
    return SiliconDna::is_valid(hi) && (hi & kReservedMask) == 0U;
}

} // namespace SurgicalCore::HAL
