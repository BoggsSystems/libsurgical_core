#ifndef SURGICAL_FPGA_UAPI_H
#define SURGICAL_FPGA_UAPI_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/ioctl.h>
#else
#include <stdint.h>
#include <sys/ioctl.h>
#endif

#define SURGICAL_FPGA_DEV_NAME             "surgical_fpga0"
#define SURGICAL_FPGA_BAR0_HW_SIZE         4096  // 4 KiB physical PCIe BAR0 MMIO window
#define SURGICAL_FPGA_BAR0_SIZE            4096  // Userspace mmap BAR0 window

// Xilinx 7-Series Artix-7 (TE0712 XC7A100T) PCIe Endpoint Identifiers
#define SURGICAL_PCI_VENDOR_XILINX         0x10EE
#define SURGICAL_PCI_DEVICE_ARTIX7         0x7024
#define SURGICAL_PCI_SUBVENDOR_BOGGS       0xB066
#define SURGICAL_PCI_SUBDEVICE_SC200       0x0200

// SC-200 REV 2.2 PCIe Link Contract (Trenz TE0712-02, XC7A100T-2FGG484I 7-Series Integrated PCIe Block)
//   - PCIe Gen2 5.0 GT/s (PCI_EXP_LNKSTA_CLS_5_0GB), lane width x1/x2/x4 (default x4)
//   - 100 MHz HCSL REFCLK (MGTREFCLK)
//   - Gen1 2.5 GT/s or narrower-than-expected width = DEGRADED (probe fails unless overridden)
#define SURGICAL_PCIE_SPEED_CODE_2_5GT      1U   // PCI_EXP_LNKSTA_CLS_2_5GB (Gen1, degraded)
#define SURGICAL_PCIE_SPEED_CODE_5_0GT      2U   // PCI_EXP_LNKSTA_CLS_5_0GB (Gen2, contracted)
#define SURGICAL_PCIE_EXPECTED_SPEED_CODE   SURGICAL_PCIE_SPEED_CODE_5_0GT
#define SURGICAL_PCIE_EXPECTED_GTS_X10      50U  // 5.0 GT/s
#define SURGICAL_PCIE_DEFAULT_LANES         4U   // x4 default (x1/x2 builds supported)
#define SURGICAL_PCIE_REFCLK_MHZ            100U // HCSL

// SurgicalCore OS v1.0 Memory-Mapped PCIe BAR0 Register Map (0x0000 - 0x0090)
#define SURGICAL_REG_MAGIC_ID               0x0000 // RO: 0x53434F52 ("SCOR")
#define SURGICAL_REG_FIRMWARE_VERSION       0x0004 // RO: 0x00010000 (v1.0.0)
#define SURGICAL_REG_SYSTEM_CONTROL         0x0008 // RW: [0]:Arm, [1]:LaserEn, [2]:Reset, [3]:ParityEn, [4]:UnderrunEn
#define SURGICAL_REG_STATUS_FLAGS           0x000C // RO: [0]:Ready, [1]:Act, [2]:InterlockOK, [3]:Empty, [4]:Full
#define SURGICAL_REG_SHUTTER_STATE          0x0010 // RO: 0=Safe, 1=Armed, 2=Open, 3=Fault
#define SURGICAL_REG_WATCHDOG_HEARTBEAT     0x0014 // RW: Host timestamp heartbeat kick
#define SURGICAL_REG_INTERLOCK_CAUSE        0x0018 // RO: Latched SAF-01 fault cause (0..11)
#define SURGICAL_REG_AOM_RF_STATE           0x001C // RO: Stage 1 electronic AOM gate (<1.0 us)
#define SURGICAL_REG_GALVO_QUEUE_HEAD       0x0020 // RO: Hardware 64-bit FIFO producer head
#define SURGICAL_REG_GALVO_QUEUE_TAIL       0x0024 // RO: Hardware 64-bit FIFO consumer tail
#define SURGICAL_REG_ESTOP_STATE            0x0028 // RO: Physical E-Stop loop (1=Closed/OK, 0=Tripped)
#define SURGICAL_REG_MOTION_DISPLACEMENT_UM 0x002C // RW: Residual tissue displacement (um)
#define SURGICAL_REG_CRATER_DEPTH_UM        0x0030 // RW: Accumulated ablation crater depth (um)
#define SURGICAL_REG_ENERGY_DELIVERED_UJ    0x0034 // RO: Cumulative delivered pulse energy (uJ)
#define SURGICAL_REG_VAPORIZED_VOXELS       0x0038 // RO: Vaporized cellular voxel count
#define SURGICAL_REG_MOTION_LIMIT_UM        0x003C // RW: Programmable motion trip ceiling (um)

// Host-to-FPGA 64-bit Multi-PHY Actuator Frame FIFO Push Port
#define SURGICAL_REG_FIFO_PUSH_LO           0x0040 // RW: Lower 32 bits of 64-bit actuator frame
#define SURGICAL_REG_FIFO_PUSH_HI           0x0044 // RW: Upper 32 bits; write commits 64-bit frame to FIFO
#define SURGICAL_REG_FIFO_DEPTH             0x0048 // RO: Current 64-bit FIFO occupancy (0..1024)
#define SURGICAL_REG_FIFO_CTRL              0x004C // RW: [0]: Flush hardware FIFO

// Pneumatic Manifold ADCs, Coaxial Purge, Micro-Stage Tile & Aiming Reticle (0x0050 - 0x0074)
#define SURGICAL_REG_PNEUMATIC_CH0_MMHG     0x0050 // RW: Pneumatic pressure ADC Ch0 (mmHg * 10)
#define SURGICAL_REG_PNEUMATIC_CH1_MMHG     0x0054 // RW: Pneumatic pressure ADC Ch1 (mmHg * 10)
#define SURGICAL_REG_PNEUMATIC_CH2_MMHG     0x0058 // RW: Pneumatic pressure ADC Ch2 (mmHg * 10)
#define SURGICAL_REG_PNEUMATIC_CH3_MMHG     0x005C // RW: Pneumatic pressure ADC Ch3 (mmHg * 10)
#define SURGICAL_REG_DRY_PURGE_MLPM         0x0060 // RW: Coaxial dry gas purge flow (mL/min)
#define SURGICAL_REG_STAGE_TILE_X_UM        0x0064 // RW: Internal 2-axis piezo carriage X (signed um)
#define SURGICAL_REG_STAGE_TILE_Y_UM        0x0068 // RW: Internal 2-axis piezo carriage Y (signed um)
#define SURGICAL_REG_MANIFOLD_VENT_ALLOW    0x006C // RW: 0=Plume flush locked, 1=Safe to vent suction
#define SURGICAL_REG_AIMING_BEAM_CTRL       0x0070 // RW: Class 2 aiming reticle enable (blanked when AOM active)
#define SURGICAL_REG_AIMING_BEAM_XY         0x0074 // RW: Packed aiming reticle target {y_um[31:16], x_um[15:0]}

// Multi-Modal v1.0 SDF Safety Floor & Multi-PHY Configuration (0x0078 - 0x0088)
#define SURGICAL_REG_MIN_SDF_UM             0x0078 // RW: Signed 3D clearance to critical structure (um)
#define SURGICAL_REG_SAFETY_FLOOR_UM        0x007C // RW: Minimum allowed SDF safety floor (um; 0=disabled)
#define SURGICAL_REG_PACER_CYCLES           0x0080 // RW: Clock cycles per FIFO pop (0=5000 [20 kHz @ 100 MHz])
#define SURGICAL_REG_ACTIVE_PHY_MASK        0x0084 // RW: [5:0]:Enabled PHYs, [30]:UnderrunEn, [31]:ParityEn
#define SURGICAL_REG_FAULT_CLK_DELTA        0x0088 // RO: Latched clock-cycle delta from fault to cutoff (<=2)

// SC-200 REV 2.2: 57-bit Xilinx 7-Series DNA_PORT silicon identity (0x008C - 0x0090, RO)
#define SURGICAL_REG_SILICON_DNA_LO         0x008C // RO: dna[31:0]
#define SURGICAL_REG_SILICON_DNA_HI         0x0090 // RO: [24:0]=dna[56:32], [30:25]=0, [31]=dna_valid
#define SURGICAL_FPGA_REG_SILICON_DNA_LO    SURGICAL_REG_SILICON_DNA_LO
#define SURGICAL_FPGA_REG_SILICON_DNA_HI    SURGICAL_REG_SILICON_DNA_HI
#define SURGICAL_DNA_HI_VALID_BIT           0x80000000U
#define SURGICAL_DNA_HI_MASK                0x01FFFFFFU            // dna[56:32]
#define SURGICAL_DNA_57_MASK                0x01FFFFFFFFFFFFFFULL
#define SURGICAL_DNA_SIMULATION_57          0x01A2B3C4D5E6F789ULL  // Deterministic sim/emulation DNA

#define SURGICAL_FPGA_MAGIC_VAL             0x53434F52U // "SCOR" in ASCII
#define SURGICAL_FPGA_FW_VER_VAL            0x00010000U // v1.0.0

#define SURGICAL_GALVO_QUEUE_CAPACITY       1024

// XY2-100 Hardware Galvo Command Word
struct surgical_galvo_cmd {
    int16_t x_counts;        // 16-bit signed XY2-100 position count (-32768 to 32767)
    int16_t y_counts;        // 16-bit signed XY2-100 position count (-32768 to 32767)
    uint16_t dwell_time_us;  // Spot dwell time in microseconds
    uint8_t laser_gate;      // 1: Pulse gate open (active ablation), 0: Slew/transition move
    uint8_t flags;           // Bit 0: positive margin, Bit 1: transition slew
};

// Batch submission wrapper for legacy galvo IOCTL
struct surgical_galvo_burst {
    uint32_t count;
    uint32_t flags;
    struct surgical_galvo_cmd commands[256];
};

// Multi-Modal v1.0 64-bit Packed Actuator Frame Burst (PHYs 0..5)
struct surgical_actuator_frame64_burst {
    uint32_t count;
    uint32_t reserved;
    uint64_t frames[256];
};

// Signed 3D SDF safety floor update payload
struct surgical_sdf_safety_update {
    int32_t min_sdf_um;
    int32_t safety_floor_um;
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

// SC-200 REV 2.2 PCIe link snapshot (captured at probe from PCI_EXP_LNKSTA / PCI_EXP_LNKCAP)
// All fields are 32-bit: identical layout for C/C++, kernel/userspace, LP64/ILP32 (48 bytes).
struct surgical_fpga_link_info {
    uint32_t cur_speed_code;     // PCI_EXP_LNKSTA_CLS: 1=2.5 GT/s (Gen1), 2=5.0 GT/s (Gen2), 0=unknown
    uint32_t cur_speed_gts_x10;  // Negotiated speed in GT/s * 10 (25, 50, ...; 0=unknown)
    uint32_t cur_width;          // PCI_EXP_LNKSTA_NLW: negotiated lanes (1, 2, 4)
    uint32_t max_speed_code;     // PCI_EXP_LNKCAP_SLS: endpoint-capable speed code
    uint32_t max_speed_gts_x10;  // Endpoint-capable speed in GT/s * 10
    uint32_t max_width;          // PCI_EXP_LNKCAP_MLW: endpoint-capable lanes
    uint32_t expected_width;     // expected_lanes module param (default 4)
    uint32_t gen2_ok;            // 1 if negotiated speed >= 5.0 GT/s
    uint32_t degraded;           // 1 if Gen1 or narrower than expected_width
    uint32_t override_allowed;   // 1 if allow_degraded_link=1 (probe continued despite degradation)
    uint32_t emulated;           // 1 in emulate_without_hw CI mode (nominal Gen2 x4 reported)
    uint32_t reserved;
};

// SC-200 REV 2.2 57-bit DNA_PORT silicon identity (BAR0 0x08C / 0x090)
struct surgical_fpga_silicon_dna {
    uint32_t dna_lo;             // Raw REG_SILICON_DNA_LO
    uint32_t dna_hi;             // Raw REG_SILICON_DNA_HI
    uint64_t dna_57;             // ((dna_hi & 0x01FFFFFF) << 32) | dna_lo
    uint32_t valid;              // dna_hi[31]
    uint32_t reserved;
};

// DMA Circular Ring Buffer Constants
#define SURGICAL_DMA_SLOT_SIZE              1048576   // 1 MB per B-scan (512 A-scans * 1024 samples * 2 bytes)
#define SURGICAL_DMA_RING_SLOTS             4         // 4 circular frame slots
#define SURGICAL_DMA_TOTAL_SIZE             (SURGICAL_DMA_SLOT_SIZE * SURGICAL_DMA_RING_SLOTS) // 4 MB
#define SURGICAL_DMA_MMAP_OFFSET            0x10000000 // 256 MB offset for DMA mmap

// Interrupt Event Bitmask Codes
#define SURGICAL_IRQ_NONE                   0x00000000U
#define SURGICAL_IRQ_ESTOP_TRIP             0x00000001U
#define SURGICAL_IRQ_DMA_FRAME_READY        0x00000002U
#define SURGICAL_IRQ_SAF01_FAULT            0x00000004U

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
#define SURGICAL_IOC_ARM_LASER              _IO(SURGICAL_IOC_MAGIC, 1)
#define SURGICAL_IOC_DROP_LASER             _IO(SURGICAL_IOC_MAGIC, 2)
#define SURGICAL_IOC_FEED_WATCHDOG          _IOW(SURGICAL_IOC_MAGIC, 3, uint64_t)
#define SURGICAL_IOC_TRIGGER_ESTOP          _IOW(SURGICAL_IOC_MAGIC, 4, uint32_t)
#define SURGICAL_IOC_RESET_INTERLOCK        _IO(SURGICAL_IOC_MAGIC, 5)
#define SURGICAL_IOC_GET_STATUS             _IOR(SURGICAL_IOC_MAGIC, 6, struct surgical_driver_status)
#define SURGICAL_IOC_DMA_START              _IO(SURGICAL_IOC_MAGIC, 10)
#define SURGICAL_IOC_DMA_STOP               _IO(SURGICAL_IOC_MAGIC, 11)
#define SURGICAL_IOC_DMA_GET_FRAME          _IOR(SURGICAL_IOC_MAGIC, 12, struct surgical_dma_frame_info)
#define SURGICAL_IOC_DMA_RELEASE_FRAME      _IOW(SURGICAL_IOC_MAGIC, 13, uint32_t)
#define SURGICAL_IOC_SUBMIT_GALVO_BURST     _IOWR(SURGICAL_IOC_MAGIC, 20, struct surgical_galvo_burst)
#define SURGICAL_IOC_GET_CRATER_TELEMETRY   _IOR(SURGICAL_IOC_MAGIC, 21, struct surgical_crater_telemetry)
#define SURGICAL_IOC_CLEAR_GALVO_QUEUE      _IO(SURGICAL_IOC_MAGIC, 22)
#define SURGICAL_IOC_PUSH_FRAME64           _IOW(SURGICAL_IOC_MAGIC, 23, uint64_t)
#define SURGICAL_IOC_PUSH_FRAME64_BURST     _IOW(SURGICAL_IOC_MAGIC, 24, struct surgical_actuator_frame64_burst)
#define SURGICAL_IOC_SET_PHY_MASK           _IOW(SURGICAL_IOC_MAGIC, 25, uint32_t)
#define SURGICAL_IOC_UPDATE_SDF_SAFETY      _IOW(SURGICAL_IOC_MAGIC, 26, struct surgical_sdf_safety_update)
// SC-200 REV 2.2 PCIe Gen2 link & silicon identity queries
#define SURGICAL_IOC_GET_LINK_INFO          _IOR(SURGICAL_IOC_MAGIC, 30, struct surgical_fpga_link_info)
#define SURGICAL_IOC_GET_SILICON_DNA        _IOR(SURGICAL_IOC_MAGIC, 31, struct surgical_fpga_silicon_dna)
#define SURGICAL_FPGA_IOC_GET_LINK_INFO     SURGICAL_IOC_GET_LINK_INFO
#define SURGICAL_FPGA_IOC_GET_SILICON_DNA   SURGICAL_IOC_GET_SILICON_DNA

#endif // SURGICAL_FPGA_UAPI_H
