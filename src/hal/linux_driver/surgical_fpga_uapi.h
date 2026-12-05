#ifndef SURGICAL_FPGA_UAPI_H
#define SURGICAL_FPGA_UAPI_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/ioctl.h>
#else
#include <stdint.h>
#include <sys/ioctl.h>
#endif

#define SURGICAL_FPGA_DEV_NAME "surgical_fpga0"
#define SURGICAL_FPGA_BAR0_SIZE 65536 // 64 KB window

// AMD Zynq UltraScale+ Memory-Mapped PCIe BAR0 Register Offsets
#define SURGICAL_REG_MAGIC_ID             0x0000 // Expected: 0x53434F52 ("SCOR")
#define SURGICAL_REG_FIRMWARE_VERSION      0x0004 // 0x00010000 (v1.0.0)
#define SURGICAL_REG_SYSTEM_CONTROL        0x0008 // Bit 0: Master Arm, Bit 1: Laser Enable, Bit 2: Reset
#define SURGICAL_REG_STATUS_FLAGS          0x000C // Bit 0: Ready, Bit 1: Laser Active, Bit 2: Interlock Ok
#define SURGICAL_REG_SHUTTER_STATE         0x0010 // 0: Safe/Dropped, 1: Armed, 2: Open/Firing, 3: Fault
#define SURGICAL_REG_WATCHDOG_HEARTBEAT    0x0014 // Host writes timestamp; timeout trips interlock
#define SURGICAL_REG_INTERLOCK_CAUSE       0x0018 // Latched fault cause
#define SURGICAL_REG_GALVO_QUEUE_HEAD      0x0020 // Galvo command queue head index
#define SURGICAL_REG_GALVO_QUEUE_TAIL      0x0024 // Galvo command queue tail index
#define SURGICAL_REG_ESTOP_STATE           0x0028 // Physical E-Stop button loop state (0=Open/Tripped, 1=Closed/OK)
#define SURGICAL_REG_MOTION_DISPLACEMENT_UM 0x002C // Injected displacement in microns
#define SURGICAL_REG_CRATER_DEPTH_UM       0x0030 // Accumulated crater depth in microns
#define SURGICAL_REG_ENERGY_DELIVERED_UJ   0x0034 // Cumulative delivered optical energy in uJ
#define SURGICAL_REG_VAPORIZED_VOXELS      0x0038 // Count of vaporized cellular voxels

#define SURGICAL_FPGA_MAGIC_VAL            0x53434F52 // "SCOR" in ASCII
#define SURGICAL_FPGA_FW_VER_VAL           0x00010000 // v1.0.0

#define SURGICAL_GALVO_QUEUE_CAPACITY      1024

// XY2-100 Hardware Galvo Command Word
struct surgical_galvo_cmd {
    int16_t x_counts;        // 16-bit signed XY2-100 position count (-32768 to 32767)
    int16_t y_counts;        // 16-bit signed XY2-100 position count (-32768 to 32767)
    uint16_t dwell_time_us;  // Spot dwell time in microseconds
    uint8_t laser_gate;      // 1: Pulse gate open (active ablation), 0: Slew/transition move
    uint8_t flags;           // Bit 0: positive margin, Bit 1: transition slew
};

// Batch submission wrapper for IOCTL
struct surgical_galvo_burst {
    uint32_t count;
    uint32_t flags;
    struct surgical_galvo_cmd commands[256]; // Burst chunks up to 256
};

// Real-time crater ablation telemetry
struct surgical_crater_telemetry {
    uint32_t crater_depth_um;
    uint32_t energy_delivered_uj;
    uint32_t vaporized_voxels;
    uint32_t executed_commands;
    uint32_t queue_depth;
};

// Status structure for IOCTL query
struct surgical_driver_status {
    uint32_t is_cleared;
    uint32_t shutter_state;
    uint32_t active_fault;
    uint64_t last_heartbeat_timestamp_ns;
    uint32_t queue_pending_commands;
    uint32_t irq_count;
};

// DMA Circular Ring Buffer Constants
#define SURGICAL_DMA_SLOT_SIZE            1048576   // 1 MB per B-scan (512 A-scans * 1024 samples * 2 bytes)
#define SURGICAL_DMA_RING_SLOTS           4         // 4 circular frame slots
#define SURGICAL_DMA_TOTAL_SIZE           (SURGICAL_DMA_SLOT_SIZE * SURGICAL_DMA_RING_SLOTS) // 4 MB
#define SURGICAL_DMA_MMAP_OFFSET          0x10000000 // 256 MB offset for DMA mmap

// Interrupt Event Codes
#define SURGICAL_IRQ_NONE                 0
#define SURGICAL_IRQ_ESTOP_TRIP           1
#define SURGICAL_IRQ_DMA_FRAME_READY      2

// DMA Frame Metadata
struct surgical_dma_frame_info {
    uint32_t slot_index;
    uint64_t frame_index;
    uint64_t timestamp_ns;
    uint32_t line_count;
    uint32_t pixels_per_line;
    uint32_t dropped_frames;
};

// IOCTL Definitions
#define SURGICAL_IOC_MAGIC 'M'
#define SURGICAL_IOC_ARM_LASER            _IO(SURGICAL_IOC_MAGIC, 1)
#define SURGICAL_IOC_DROP_LASER           _IO(SURGICAL_IOC_MAGIC, 2)
#define SURGICAL_IOC_FEED_WATCHDOG        _IOW(SURGICAL_IOC_MAGIC, 3, uint64_t)
#define SURGICAL_IOC_TRIGGER_ESTOP        _IOW(SURGICAL_IOC_MAGIC, 4, uint32_t)
#define SURGICAL_IOC_RESET_INTERLOCK      _IO(SURGICAL_IOC_MAGIC, 5)
#define SURGICAL_IOC_GET_STATUS           _IOR(SURGICAL_IOC_MAGIC, 6, struct surgical_driver_status)
#define SURGICAL_IOC_DMA_START            _IO(SURGICAL_IOC_MAGIC, 10)
#define SURGICAL_IOC_DMA_STOP             _IO(SURGICAL_IOC_MAGIC, 11)
#define SURGICAL_IOC_DMA_GET_FRAME        _IOR(SURGICAL_IOC_MAGIC, 12, struct surgical_dma_frame_info)
#define SURGICAL_IOC_DMA_RELEASE_FRAME    _IOW(SURGICAL_IOC_MAGIC, 13, uint32_t)
#define SURGICAL_IOC_SUBMIT_GALVO_BURST   _IOWR(SURGICAL_IOC_MAGIC, 20, struct surgical_galvo_burst)
#define SURGICAL_IOC_GET_CRATER_TELEMETRY _IOR(SURGICAL_IOC_MAGIC, 21, struct surgical_crater_telemetry)
#define SURGICAL_IOC_CLEAR_GALVO_QUEUE    _IO(SURGICAL_IOC_MAGIC, 22)

#endif // SURGICAL_FPGA_UAPI_H
