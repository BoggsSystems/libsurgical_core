// SPDX-License-Identifier: MIT
/*
 * SurgicalCore Medical Robotics - Linux PCIe BAR0 & Coherent DMA Kernel Driver
 * Hardware Target: Trenz TE0712-02 (Xilinx Artix-7 XC7A100T-2FGG484I, 0x10EE:0x7024,
 *                  Boggs Systems Subvendor 0xB066:0x0200)
 *
 * Implements:
 *   - Real <linux/pci.h> struct pci_driver (pci_enable_device, pci_request_regions,
 *     pci_set_master, pci_iomap BAR0 4096B, dma_alloc_coherent 4MB ring,
 *     pci_alloc_irq_vectors MSI interrupt handler waking poll/read waitqueue on SAF-01 fault)
 *   - Zero-copy userspace BAR0 MMIO mmap() & coherent DMA ring mmap()
 *   - Explicit module_param(emulate_without_hw, bool, 0444) fallback strictly for
 *     headless CI VMs without physical Xilinx PCIe silicon.
 *   - SC-200 REV 2.2 PCIe link contract enforcement at probe: Artix-7 7-Series
 *     integrated PCIe block, Gen2 5.0 GT/s, x1/x2/x4 (default x4), 100 MHz HCSL
 *     REFCLK. Gen1 2.5 GT/s or a link narrower than expected_lanes fails probe
 *     unless allow_degraded_link=1. Faster-than-Gen2 links only warn.
 *   - 57-bit DNA_PORT silicon identity (BAR0 0x08C/0x090) via ioctl and sysfs.
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/kernel.h>
#include <linux/pci.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include <linux/uaccess.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/version.h>
#include <linux/bitfield.h>

#include "surgical_fpga_uapi.h"

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("Boggs Systems");
MODULE_DESCRIPTION("SurgicalCore Xilinx Artix-7 PCIe BAR0, MSI & Coherent DMA Driver");
MODULE_VERSION("2.0.0");

static bool emulate_without_hw = false;
module_param(emulate_without_hw, bool, 0444);
MODULE_PARM_DESC(emulate_without_hw,
                 "Enable RAM-backed BAR0/DMA emulation solely for CI VMs without physical PCIe silicon");

static bool allow_degraded_link = false;
module_param(allow_degraded_link, bool, 0444);
MODULE_PARM_DESC(allow_degraded_link,
                 "Bench-only override: continue probe on a degraded PCIe link (Gen1 2.5 GT/s or fewer lanes than expected_lanes)");

static uint expected_lanes = SURGICAL_PCIE_DEFAULT_LANES;
module_param(expected_lanes, uint, 0444);
MODULE_PARM_DESC(expected_lanes,
                 "Expected negotiated PCIe lane width for this TE0712-02 build: 1, 2 or 4 (default 4)");

struct surgical_fpga_dev {
    struct pci_dev *pdev;
    bool is_emulated;
    bool chrdev_ready;

    dev_t devt;
    struct cdev cdev;
    struct class *class;
    struct device *device;

    /* Physical PCIe BAR0 MMIO (pci_iomap) or CI emulation fallback page */
    void __iomem *bar0_iomem;
    resource_size_t bar0_phys;
    resource_size_t bar0_len;
    struct page *bar0_pages;
    unsigned int bar0_order;
    void *bar0_virt;

    /* Coherent PCIe DMA Ring Buffer (4 MB) or CI emulation fallback pages */
    dma_addr_t dma_handle;
    void *dma_virt;
    struct page *dma_pages;
    unsigned int dma_order;

    int msi_irq;

    /* SC-200 REV 2.2 PCIe Gen2 link snapshot captured at probe */
    struct surgical_fpga_link_info link_info;

    bool dma_active;
    struct hrtimer dma_timer;
    ktime_t dma_interval;

    uint32_t dma_head_slot;
    uint32_t dma_tail_slot;
    uint32_t dma_slots_in_use;
    uint64_t dma_frame_counter;
    uint32_t dma_dropped_count;
    uint64_t dma_slot_timestamps[SURGICAL_DMA_RING_SLOTS];
    uint64_t dma_slot_frame_indices[SURGICAL_DMA_RING_SLOTS];

    spinlock_t lock;
    wait_queue_head_t irq_wait;
    uint32_t irq_pending;
    uint32_t irq_count;

    uint32_t shutter_state;
    uint32_t interlock_cause;
    uint32_t is_cleared;
    uint64_t last_heartbeat_ns;

    /* Emulation-mode FIFO & telemetry shadow */
    struct surgical_galvo_cmd galvo_fifo[SURGICAL_GALVO_QUEUE_CAPACITY];
    uint32_t galvo_head;
    uint32_t galvo_tail;
    uint32_t galvo_count;
    uint32_t executed_galvo_cmds;
    uint32_t crater_depth_um;
    uint32_t energy_delivered_uj;
    uint32_t vaporized_voxels;
};

static struct surgical_fpga_dev g_dev;
static bool g_pci_driver_registered;
static bool g_pci_device_probed;

static inline uint32_t sc_bar0_read32(struct surgical_fpga_dev *dev, uint32_t offset) {
    if (!dev->is_emulated && dev->bar0_iomem)
        return ioread32((uint8_t __iomem *)dev->bar0_iomem + offset);
    if (dev->bar0_virt)
        return ((volatile uint32_t *)dev->bar0_virt)[offset / 4];
    return 0xFFFFFFFFU;
}

static inline void sc_bar0_write32(struct surgical_fpga_dev *dev, uint32_t offset, uint32_t val) {
    if (!dev->is_emulated && dev->bar0_iomem) {
        iowrite32(val, (uint8_t __iomem *)dev->bar0_iomem + offset);
        return;
    }
    if (dev->bar0_virt)
        ((volatile uint32_t *)dev->bar0_virt)[offset / 4] = val;
}

static inline void sync_emulated_bar0_status(struct surgical_fpga_dev *dev) {
    uint32_t *regs;
    if (!dev->is_emulated || !dev->bar0_virt)
        return;
    regs = (uint32_t *)dev->bar0_virt;
    regs[SURGICAL_REG_SHUTTER_STATE / 4]       = dev->shutter_state;
    regs[SURGICAL_REG_INTERLOCK_CAUSE / 4]     = dev->interlock_cause;
    regs[SURGICAL_REG_ESTOP_STATE / 4]         = (dev->interlock_cause == 1) ? 0 : 1;
    regs[SURGICAL_REG_STATUS_FLAGS / 4]        = 0x1U | (dev->is_cleared ? 0x4U : 0x0U) |
                                                 (dev->shutter_state == 2 ? 0x2U : 0x0U) |
                                                 (dev->galvo_count == 0 ? 0x8U : 0x0U);
    regs[SURGICAL_REG_GALVO_QUEUE_HEAD / 4]    = dev->galvo_head;
    regs[SURGICAL_REG_GALVO_QUEUE_TAIL / 4]    = dev->galvo_tail;
    regs[SURGICAL_REG_FIFO_DEPTH / 4]          = dev->galvo_count;
    regs[SURGICAL_REG_CRATER_DEPTH_UM / 4]     = dev->crater_depth_um;
    regs[SURGICAL_REG_ENERGY_DELIVERED_UJ / 4] = dev->energy_delivered_uj;
    regs[SURGICAL_REG_VAPORIZED_VOXELS / 4]    = dev->vaporized_voxels;
}

/* =========================================================================
 * SC-200 REV 2.2 Silicon DNA & PCIe Gen2 Link Contract Helpers
 * ========================================================================= */
static void sc_read_silicon_dna(struct surgical_fpga_dev *dev, struct surgical_fpga_silicon_dna *dna) {
    memset(dna, 0, sizeof(*dna));
    dna->dna_lo = sc_bar0_read32(dev, SURGICAL_REG_SILICON_DNA_LO);
    dna->dna_hi = sc_bar0_read32(dev, SURGICAL_REG_SILICON_DNA_HI);
    dna->dna_57 = (((uint64_t)(dna->dna_hi & SURGICAL_DNA_HI_MASK)) << 32) | (uint64_t)dna->dna_lo;
    dna->valid  = (dna->dna_hi & SURGICAL_DNA_HI_VALID_BIT) ? 1U : 0U;
}

/* PCI_EXP_LNKSTA_CLS / PCI_EXP_LNKCAP_SLS encoding -> GT/s x10 (informational decode only) */
static uint32_t sc_link_speed_code_to_gts_x10(uint32_t code) {
    switch (code) {
    case SURGICAL_PCIE_SPEED_CODE_2_5GT: return 25U;
    case SURGICAL_PCIE_SPEED_CODE_5_0GT: return 50U;
    case 3U: return 80U;   /* faster than contract: warn only */
    case 4U: return 160U;
    case 5U: return 320U;
    default: return 0U;
    }
}

static void sc_fill_emulated_link_info(struct surgical_fpga_dev *dev) {
    struct surgical_fpga_link_info *li = &dev->link_info;
    uint32_t lanes = (expected_lanes == 1U || expected_lanes == 2U || expected_lanes == 4U)
                         ? expected_lanes : SURGICAL_PCIE_DEFAULT_LANES;

    memset(li, 0, sizeof(*li));
    li->cur_speed_code    = SURGICAL_PCIE_EXPECTED_SPEED_CODE;
    li->cur_speed_gts_x10 = SURGICAL_PCIE_EXPECTED_GTS_X10;
    li->cur_width         = lanes;
    li->max_speed_code    = SURGICAL_PCIE_EXPECTED_SPEED_CODE;
    li->max_speed_gts_x10 = SURGICAL_PCIE_EXPECTED_GTS_X10;
    li->max_width         = lanes;
    li->expected_width    = lanes;
    li->gen2_ok           = 1U;
    li->override_allowed  = allow_degraded_link ? 1U : 0U;
    li->emulated          = 1U;
}

/*
 * Capture PCI_EXP_LNKSTA/LNKCAP and enforce the SC-200 REV 2.2 Gen2 contract:
 *   - expected: 5.0 GT/s (PCI_EXP_LNKSTA_CLS_5_0GB) at expected_lanes (x1/x2/x4)
 *   - Gen1 2.5 GT/s or narrower link: dev_warn + -ENODEV unless allow_degraded_link=1
 *   - anything faster than 5.0 GT/s: dev_warn only (never required)
 */
static int sc_check_pcie_link(struct surgical_fpga_dev *dev, struct pci_dev *pdev) {
    struct surgical_fpga_link_info *li = &dev->link_info;
    u16 lnksta = 0;
    u32 lnkcap = 0;
    bool slow;
    bool narrow;
    int ret;

    memset(li, 0, sizeof(*li));

    if (expected_lanes != 1U && expected_lanes != 2U && expected_lanes != 4U) {
        dev_warn(&pdev->dev, "expected_lanes=%u invalid (TE0712-02 supports x1/x2/x4); using x%u\n",
                 expected_lanes, SURGICAL_PCIE_DEFAULT_LANES);
        expected_lanes = SURGICAL_PCIE_DEFAULT_LANES;
    }
    li->expected_width   = expected_lanes;
    li->override_allowed = allow_degraded_link ? 1U : 0U;

    if (!pci_is_pcie(pdev)) {
        dev_err(&pdev->dev, "Device exposes no PCI Express capability; cannot verify Gen2 link\n");
        li->degraded = 1U;
        return allow_degraded_link ? 0 : -ENODEV;
    }

    ret = pcie_capability_read_word(pdev, PCI_EXP_LNKSTA, &lnksta);
    if (ret) {
        dev_err(&pdev->dev, "Failed to read PCI_EXP_LNKSTA: %d\n", ret);
        return pcibios_err_to_errno(ret);
    }
    ret = pcie_capability_read_dword(pdev, PCI_EXP_LNKCAP, &lnkcap);
    if (ret) {
        dev_err(&pdev->dev, "Failed to read PCI_EXP_LNKCAP: %d\n", ret);
        return pcibios_err_to_errno(ret);
    }

    li->cur_speed_code    = (uint32_t)(lnksta & PCI_EXP_LNKSTA_CLS);
    li->cur_speed_gts_x10 = sc_link_speed_code_to_gts_x10(li->cur_speed_code);
    li->cur_width         = (uint32_t)FIELD_GET(PCI_EXP_LNKSTA_NLW, lnksta);
    li->max_speed_code    = (uint32_t)(lnkcap & PCI_EXP_LNKCAP_SLS);
    li->max_speed_gts_x10 = sc_link_speed_code_to_gts_x10(li->max_speed_code);
    li->max_width         = (uint32_t)FIELD_GET(PCI_EXP_LNKCAP_MLW, lnkcap);

    slow   = li->cur_speed_code < PCI_EXP_LNKSTA_CLS_5_0GB;
    narrow = li->cur_width < expected_lanes;
    li->gen2_ok  = slow ? 0U : 1U;
    li->degraded = (slow || narrow) ? 1U : 0U;

    dev_info(&pdev->dev,
             "PCIe link: %u.%u GT/s x%u (endpoint cap %u.%u GT/s x%u); SC-200 contract Gen2 5.0 GT/s x%u, 100 MHz HCSL REFCLK\n",
             li->cur_speed_gts_x10 / 10U, li->cur_speed_gts_x10 % 10U, li->cur_width,
             li->max_speed_gts_x10 / 10U, li->max_speed_gts_x10 % 10U, li->max_width,
             expected_lanes);

    if (li->cur_speed_code > PCI_EXP_LNKSTA_CLS_5_0GB)
        dev_warn(&pdev->dev,
                 "PCIe link reports %u.%u GT/s, faster than the contracted Gen2 5.0 GT/s (Artix-7 7-Series PCIe block); continuing\n",
                 li->cur_speed_gts_x10 / 10U, li->cur_speed_gts_x10 % 10U);

    if (li->degraded) {
        dev_warn(&pdev->dev,
                 "DEGRADED PCIe link: %s%s%s (got %u.%u GT/s x%u, expected 5.0 GT/s x%u)\n",
                 slow ? "below Gen2 5.0 GT/s" : "",
                 (slow && narrow) ? ", " : "",
                 narrow ? "narrower than expected_lanes" : "",
                 li->cur_speed_gts_x10 / 10U, li->cur_speed_gts_x10 % 10U, li->cur_width,
                 expected_lanes);
        if (!allow_degraded_link) {
            dev_err(&pdev->dev,
                    "Refusing to bind on degraded link (check REFCLK/lane routing; load with allow_degraded_link=1 for bench use only)\n");
            return -ENODEV;
        }
        dev_warn(&pdev->dev, "allow_degraded_link=1: continuing on degraded PCIe link (NOT for clinical use)\n");
    }
    return 0;
}

/*
 * Real PCIe MSI Interrupt Handler (wakes userspace poll/read on SAF-01 hardware fault)
 */
static irqreturn_t surgical_fpga_msi_isr(int irq, void *dev_id) {
    struct surgical_fpga_dev *dev = (struct surgical_fpga_dev *)dev_id;
    unsigned long flags;
    uint32_t status_flags;
    uint32_t cause;
    uint32_t shutter;

    (void)irq;
    spin_lock_irqsave(&dev->lock, flags);

    status_flags = sc_bar0_read32(dev, SURGICAL_REG_STATUS_FLAGS);
    cause        = sc_bar0_read32(dev, SURGICAL_REG_INTERLOCK_CAUSE);
    shutter      = sc_bar0_read32(dev, SURGICAL_REG_SHUTTER_STATE);

    dev->interlock_cause = cause;
    dev->shutter_state   = shutter;
    dev->is_cleared      = ((status_flags & 0x04U) != 0U && cause == 0U) ? 1U : 0U;

    if (!dev->is_cleared || cause != 0U) {
        dev->irq_pending |= (SURGICAL_IRQ_ESTOP_TRIP | SURGICAL_IRQ_SAF01_FAULT);
    } else {
        dev->irq_pending |= SURGICAL_IRQ_DMA_FRAME_READY;
    }
    dev->irq_count++;
    wake_up_interruptible(&dev->irq_wait);

    spin_unlock_irqrestore(&dev->lock, flags);
    return IRQ_HANDLED;
}

static enum hrtimer_restart surgical_dma_timer_cb(struct hrtimer *timer) {
    struct surgical_fpga_dev *dev = container_of(timer, struct surgical_fpga_dev, dma_timer);
    unsigned long flags;
    uint16_t *slot_buf;
    uint32_t slot;
    uint64_t now_ns = ktime_get_ns();
    int a, p;

    spin_lock_irqsave(&dev->lock, flags);
    if (!dev->dma_active || !dev->dma_virt) {
        spin_unlock_irqrestore(&dev->lock, flags);
        return HRTIMER_NORESTART;
    }

    if (dev->dma_slots_in_use >= SURGICAL_DMA_RING_SLOTS) {
        dev->dma_dropped_count++;
        spin_unlock_irqrestore(&dev->lock, flags);
        hrtimer_forward_now(timer, dev->dma_interval);
        return HRTIMER_RESTART;
    }

    slot = dev->dma_head_slot;
    slot_buf = (uint16_t *)((char *)dev->dma_virt + (slot * SURGICAL_DMA_SLOT_SIZE));

    if (dev->is_emulated) {
        for (a = 0; a < 512; a++) {
            uint16_t *line = slot_buf + (a * 1024);
            for (p = 0; p < 1024; p++) {
                uint32_t carrier = (p * 32 * 256) / 1024;
                uint16_t envelope = (p < 512) ? (28000 - p * 35) : 8000;
                line[p] = envelope + ((carrier & 0x80) ? 6000 : 0);
            }
        }
    }

    dev->dma_slot_timestamps[slot] = now_ns;
    dev->dma_slot_frame_indices[slot] = dev->dma_frame_counter++;
    dev->dma_head_slot = (slot + 1) % SURGICAL_DMA_RING_SLOTS;
    dev->dma_slots_in_use++;

    dev->irq_pending |= SURGICAL_IRQ_DMA_FRAME_READY;
    dev->irq_count++;
    wake_up_interruptible(&dev->irq_wait);

    spin_unlock_irqrestore(&dev->lock, flags);
    hrtimer_forward_now(timer, dev->dma_interval);
    return HRTIMER_RESTART;
}

static int surgical_fpga_open(struct inode *inode, struct file *filp) {
    (void)inode;
    filp->private_data = &g_dev;
    return 0;
}

static int surgical_fpga_release(struct inode *inode, struct file *filp) {
    struct surgical_fpga_dev *dev = filp->private_data;
    unsigned long flags;

    (void)inode;
    spin_lock_irqsave(&dev->lock, flags);
    dev->shutter_state = 0;
    dev->dma_active = false;
    if (!dev->is_emulated) {
        /* Fail-safe disarm on fd close: clear Arm + LaserEn bits in BAR0 REG_SYSTEM_CONTROL */
        uint32_t ctrl = sc_bar0_read32(dev, SURGICAL_REG_SYSTEM_CONTROL);
        sc_bar0_write32(dev, SURGICAL_REG_SYSTEM_CONTROL, ctrl & ~0x03U);
    } else {
        sync_emulated_bar0_status(dev);
    }
    spin_unlock_irqrestore(&dev->lock, flags);

    hrtimer_cancel(&dev->dma_timer);
    return 0;
}

static int surgical_fpga_mmap(struct file *filp, struct vm_area_struct *vma) {
    struct surgical_fpga_dev *dev = filp->private_data;
    unsigned long size = vma->vm_end - vma->vm_start;
    unsigned long pgoff = vma->vm_pgoff;

    if (pgoff == 0) {
        if (size > SURGICAL_FPGA_BAR0_SIZE)
            return -EINVAL;

        if (!dev->is_emulated) {
            vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
            return io_remap_pfn_range(vma, vma->vm_start,
                                      dev->bar0_phys >> PAGE_SHIFT,
                                      size, vma->vm_page_prot);
        }
        vma->vm_page_prot = pgprot_device(vma->vm_page_prot);
        return remap_pfn_range(vma, vma->vm_start,
                               page_to_pfn(dev->bar0_pages),
                               size, vma->vm_page_prot);
    } else if (pgoff == (SURGICAL_DMA_MMAP_OFFSET >> PAGE_SHIFT)) {
        if (size > SURGICAL_DMA_TOTAL_SIZE)
            return -EINVAL;

        if (!dev->is_emulated && dev->pdev) {
            int ret;
            vma->vm_pgoff = 0;
            ret = dma_mmap_coherent(&dev->pdev->dev, vma,
                                    dev->dma_virt, dev->dma_handle, size);
            vma->vm_pgoff = pgoff;
            return ret;
        }
        vma->vm_page_prot = pgprot_device(vma->vm_page_prot);
        return remap_pfn_range(vma, vma->vm_start,
                               page_to_pfn(dev->dma_pages),
                               size, vma->vm_page_prot);
    }

    return -EINVAL;
}

static void sc_push_frame64_locked(struct surgical_fpga_dev *dev, uint64_t frame64) {
    uint32_t lo = (uint32_t)(frame64 & 0xFFFFFFFFULL);
    uint32_t hi = (uint32_t)((frame64 >> 32) & 0xFFFFFFFFULL);

    sc_bar0_write32(dev, SURGICAL_REG_FIFO_PUSH_LO, lo);
    wmb();
    sc_bar0_write32(dev, SURGICAL_REG_FIFO_PUSH_HI, hi);

    if (dev->is_emulated) {
        dev->executed_galvo_cmds++;
        if (((hi >> 16) & 0x01U) != 0U) {
            dev->energy_delivered_uj += (hi & 0xFFFFU) ? (hi & 0xFFFFU) : 2U;
            dev->vaporized_voxels += 1U;
            if (dev->crater_depth_um < 3000U)
                dev->crater_depth_um += 1U;
        }
        sync_emulated_bar0_status(dev);
    }
}

static long surgical_fpga_ioctl(struct file *filp, unsigned int cmd, unsigned long arg) {
    struct surgical_fpga_dev *dev = filp->private_data;
    unsigned long flags;

    switch (cmd) {
    case SURGICAL_IOC_ARM_LASER:
        spin_lock_irqsave(&dev->lock, flags);
        if (!dev->is_emulated) {
            uint32_t st = sc_bar0_read32(dev, SURGICAL_REG_STATUS_FLAGS);
            uint32_t cause = sc_bar0_read32(dev, SURGICAL_REG_INTERLOCK_CAUSE);
            if ((st & 0x04U) == 0U || cause != 0U) {
                spin_unlock_irqrestore(&dev->lock, flags);
                return -EPERM;
            }
            sc_bar0_write32(dev, SURGICAL_REG_SYSTEM_CONTROL,
                            sc_bar0_read32(dev, SURGICAL_REG_SYSTEM_CONTROL) | 0x03U);
        } else {
            if (!dev->is_cleared || dev->interlock_cause != 0) {
                spin_unlock_irqrestore(&dev->lock, flags);
                return -EPERM;
            }
            dev->shutter_state = 1;
            sync_emulated_bar0_status(dev);
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;

    case SURGICAL_IOC_DROP_LASER:
        spin_lock_irqsave(&dev->lock, flags);
        dev->shutter_state = 0;
        if (!dev->is_emulated) {
            uint32_t ctrl = sc_bar0_read32(dev, SURGICAL_REG_SYSTEM_CONTROL);
            sc_bar0_write32(dev, SURGICAL_REG_SYSTEM_CONTROL, ctrl & ~0x03U);
        } else {
            sync_emulated_bar0_status(dev);
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;

    case SURGICAL_IOC_FEED_WATCHDOG: {
        uint64_t ts = 0;
        if (copy_from_user(&ts, (void __user *)arg, sizeof(ts)))
            return -EFAULT;
        spin_lock_irqsave(&dev->lock, flags);
        dev->last_heartbeat_ns = ts;
        sc_bar0_write32(dev, SURGICAL_REG_WATCHDOG_HEARTBEAT, (uint32_t)(ts & 0xFFFFFFFFULL));
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;
    }

    case SURGICAL_IOC_TRIGGER_ESTOP: {
        uint32_t cause = 1;
        if (arg && copy_from_user(&cause, (void __user *)arg, sizeof(cause)))
            return -EFAULT;
        spin_lock_irqsave(&dev->lock, flags);
        dev->shutter_state = 3;
        dev->interlock_cause = cause;
        dev->is_cleared = 0;
        if (!dev->is_emulated) {
            /* Disarm and trip motion comparator immediately on hardware */
            sc_bar0_write32(dev, SURGICAL_REG_MOTION_DISPLACEMENT_UM, 0x000FFFFFU);
            sc_bar0_write32(dev, SURGICAL_REG_SYSTEM_CONTROL, 0U);
        } else {
            dev->irq_pending |= SURGICAL_IRQ_ESTOP_TRIP;
            dev->irq_count++;
            sync_emulated_bar0_status(dev);
            wake_up_interruptible(&dev->irq_wait);
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;
    }

    case SURGICAL_IOC_RESET_INTERLOCK:
        spin_lock_irqsave(&dev->lock, flags);
        if (!dev->is_emulated) {
            uint32_t ctrl = sc_bar0_read32(dev, SURGICAL_REG_SYSTEM_CONTROL) & ~0x03U;
            sc_bar0_write32(dev, SURGICAL_REG_MOTION_DISPLACEMENT_UM, 0U);
            sc_bar0_write32(dev, SURGICAL_REG_WATCHDOG_HEARTBEAT, 1U);
            sc_bar0_write32(dev, SURGICAL_REG_SYSTEM_CONTROL, ctrl | 0x04U);
            dev->interlock_cause = sc_bar0_read32(dev, SURGICAL_REG_INTERLOCK_CAUSE);
            dev->shutter_state   = sc_bar0_read32(dev, SURGICAL_REG_SHUTTER_STATE);
            dev->is_cleared      = (dev->interlock_cause == 0U) ? 1U : 0U;
        } else {
            dev->shutter_state = 0;
            dev->interlock_cause = 0;
            dev->is_cleared = 1;
            sync_emulated_bar0_status(dev);
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;

    case SURGICAL_IOC_GET_STATUS: {
        struct surgical_driver_status status = {0};
        spin_lock_irqsave(&dev->lock, flags);
        if (!dev->is_emulated) {
            uint32_t st = sc_bar0_read32(dev, SURGICAL_REG_STATUS_FLAGS);
            uint32_t cause = sc_bar0_read32(dev, SURGICAL_REG_INTERLOCK_CAUSE);
            status.is_cleared                 = ((st & 0x04U) != 0U && cause == 0U) ? 1U : 0U;
            status.shutter_state              = sc_bar0_read32(dev, SURGICAL_REG_SHUTTER_STATE);
            status.active_fault               = cause;
            status.queue_pending_commands     = sc_bar0_read32(dev, SURGICAL_REG_FIFO_DEPTH);
        } else {
            status.is_cleared                 = dev->is_cleared;
            status.shutter_state              = dev->shutter_state;
            status.active_fault               = dev->interlock_cause;
            status.queue_pending_commands     = dev->galvo_count;
        }
        status.last_heartbeat_timestamp_ns = dev->last_heartbeat_ns;
        status.irq_count                   = dev->irq_count;
        spin_unlock_irqrestore(&dev->lock, flags);

        if (copy_to_user((void __user *)arg, &status, sizeof(status)))
            return -EFAULT;
        return 0;
    }

    case SURGICAL_IOC_DMA_START:
        spin_lock_irqsave(&dev->lock, flags);
        if (!dev->dma_active) {
            dev->dma_active = true;
            dev->dma_head_slot = 0;
            dev->dma_tail_slot = 0;
            dev->dma_slots_in_use = 0;
            dev->dma_dropped_count = 0;
            hrtimer_start(&dev->dma_timer, dev->dma_interval, HRTIMER_MODE_REL);
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;

    case SURGICAL_IOC_DMA_STOP:
        spin_lock_irqsave(&dev->lock, flags);
        dev->dma_active = false;
        spin_unlock_irqrestore(&dev->lock, flags);
        hrtimer_cancel(&dev->dma_timer);
        return 0;

    case SURGICAL_IOC_DMA_GET_FRAME: {
        struct surgical_dma_frame_info info = {0};
        spin_lock_irqsave(&dev->lock, flags);
        if (dev->dma_slots_in_use == 0) {
            spin_unlock_irqrestore(&dev->lock, flags);
            return -EAGAIN;
        }
        info.slot_index      = dev->dma_tail_slot;
        info.frame_index     = dev->dma_slot_frame_indices[dev->dma_tail_slot];
        info.timestamp_ns    = dev->dma_slot_timestamps[dev->dma_tail_slot];
        info.line_count      = 512;
        info.pixels_per_line = 1024;
        info.dropped_frames  = dev->dma_dropped_count;
        spin_unlock_irqrestore(&dev->lock, flags);

        if (copy_to_user((void __user *)arg, &info, sizeof(info)))
            return -EFAULT;
        return 0;
    }

    case SURGICAL_IOC_DMA_RELEASE_FRAME: {
        uint32_t slot = 0;
        if (copy_from_user(&slot, (void __user *)arg, sizeof(slot)))
            return -EFAULT;
        spin_lock_irqsave(&dev->lock, flags);
        if (dev->dma_slots_in_use > 0 && slot == dev->dma_tail_slot) {
            dev->dma_tail_slot = (dev->dma_tail_slot + 1) % SURGICAL_DMA_RING_SLOTS;
            dev->dma_slots_in_use--;
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;
    }

    case SURGICAL_IOC_SUBMIT_GALVO_BURST: {
        struct surgical_galvo_burst *burst;
        uint32_t i;
        burst = kmalloc(sizeof(*burst), GFP_KERNEL);
        if (!burst)
            return -ENOMEM;
        if (copy_from_user(burst, (void __user *)arg, sizeof(*burst))) {
            kfree(burst);
            return -EFAULT;
        }
        if (burst->count > 256) {
            kfree(burst);
            return -EINVAL;
        }

        spin_lock_irqsave(&dev->lock, flags);
        if (!dev->is_emulated) {
            uint32_t st = sc_bar0_read32(dev, SURGICAL_REG_STATUS_FLAGS);
            if ((st & 0x04U) == 0U) {
                spin_unlock_irqrestore(&dev->lock, flags);
                kfree(burst);
                return -EPERM;
            }
            for (i = 0; i < burst->count; i++) {
                const struct surgical_galvo_cmd *c = &burst->commands[i];
                uint64_t body = ((uint64_t)(uint16_t)c->x_counts) |
                                ((uint64_t)(uint16_t)c->y_counts << 16) |
                                ((uint64_t)(c->laser_gate ? 2U : 0U) << 32) |
                                ((uint64_t)(c->laser_gate ? 1U : 0U) << 48) |
                                ((uint64_t)(c->flags & 0x1U) << 49) |
                                (1ULL << 50); /* xy2_ctrl = 001, phy_id = 0 */
                uint64_t parity = (uint64_t)(hweight64(body) & 1ULL);
                sc_push_frame64_locked(dev, (parity << 63) | body);
            }
        } else {
            if (!dev->is_cleared || dev->interlock_cause != 0) {
                spin_unlock_irqrestore(&dev->lock, flags);
                kfree(burst);
                return -EPERM;
            }
            for (i = 0; i < burst->count; i++) {
                struct surgical_galvo_cmd c = burst->commands[i];
                dev->galvo_fifo[dev->galvo_head] = c;
                dev->galvo_head = (dev->galvo_head + 1) % SURGICAL_GALVO_QUEUE_CAPACITY;
                if (c.laser_gate) {
                    dev->energy_delivered_uj += 2;
                    dev->vaporized_voxels += 1;
                    if (dev->crater_depth_um < 3000)
                        dev->crater_depth_um += 1;
                }
                dev->galvo_tail = (dev->galvo_tail + 1) % SURGICAL_GALVO_QUEUE_CAPACITY;
                dev->executed_galvo_cmds++;
            }
            sync_emulated_bar0_status(dev);
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        kfree(burst);
        return 0;
    }

    case SURGICAL_IOC_PUSH_FRAME64: {
        uint64_t frame64 = 0;
        if (copy_from_user(&frame64, (void __user *)arg, sizeof(frame64)))
            return -EFAULT;
        spin_lock_irqsave(&dev->lock, flags);
        sc_push_frame64_locked(dev, frame64);
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;
    }

    case SURGICAL_IOC_PUSH_FRAME64_BURST: {
        struct surgical_actuator_frame64_burst *fburst;
        uint32_t i;
        fburst = kmalloc(sizeof(*fburst), GFP_KERNEL);
        if (!fburst)
            return -ENOMEM;
        if (copy_from_user(fburst, (void __user *)arg, sizeof(*fburst))) {
            kfree(fburst);
            return -EFAULT;
        }
        if (fburst->count > 256) {
            kfree(fburst);
            return -EINVAL;
        }
        spin_lock_irqsave(&dev->lock, flags);
        for (i = 0; i < fburst->count; i++)
            sc_push_frame64_locked(dev, fburst->frames[i]);
        spin_unlock_irqrestore(&dev->lock, flags);
        kfree(fburst);
        return 0;
    }

    case SURGICAL_IOC_SET_PHY_MASK: {
        uint32_t mask = 0;
        if (copy_from_user(&mask, (void __user *)arg, sizeof(mask)))
            return -EFAULT;
        spin_lock_irqsave(&dev->lock, flags);
        sc_bar0_write32(dev, SURGICAL_REG_ACTIVE_PHY_MASK, mask);
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;
    }

    case SURGICAL_IOC_UPDATE_SDF_SAFETY: {
        struct surgical_sdf_safety_update upd;
        if (copy_from_user(&upd, (void __user *)arg, sizeof(upd)))
            return -EFAULT;
        spin_lock_irqsave(&dev->lock, flags);
        sc_bar0_write32(dev, SURGICAL_REG_SAFETY_FLOOR_UM, (uint32_t)upd.safety_floor_um);
        sc_bar0_write32(dev, SURGICAL_REG_MIN_SDF_UM, (uint32_t)upd.min_sdf_um);
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;
    }

    case SURGICAL_IOC_GET_CRATER_TELEMETRY: {
        struct surgical_crater_telemetry telem = {0};
        spin_lock_irqsave(&dev->lock, flags);
        if (!dev->is_emulated) {
            telem.crater_depth_um     = sc_bar0_read32(dev, SURGICAL_REG_CRATER_DEPTH_UM);
            telem.energy_delivered_uj = sc_bar0_read32(dev, SURGICAL_REG_ENERGY_DELIVERED_UJ);
            telem.vaporized_voxels    = sc_bar0_read32(dev, SURGICAL_REG_VAPORIZED_VOXELS);
            telem.executed_commands   = sc_bar0_read32(dev, SURGICAL_REG_GALVO_QUEUE_TAIL);
            telem.queue_depth         = sc_bar0_read32(dev, SURGICAL_REG_FIFO_DEPTH);
        } else {
            telem.crater_depth_um     = dev->crater_depth_um;
            telem.energy_delivered_uj = dev->energy_delivered_uj;
            telem.vaporized_voxels    = dev->vaporized_voxels;
            telem.executed_commands   = dev->executed_galvo_cmds;
            telem.queue_depth         = dev->galvo_count;
        }
        spin_unlock_irqrestore(&dev->lock, flags);

        if (copy_to_user((void __user *)arg, &telem, sizeof(telem)))
            return -EFAULT;
        return 0;
    }

    case SURGICAL_IOC_CLEAR_GALVO_QUEUE:
        spin_lock_irqsave(&dev->lock, flags);
        if (!dev->is_emulated) {
            sc_bar0_write32(dev, SURGICAL_REG_FIFO_CTRL, 0x01U);
        } else {
            dev->galvo_head = 0;
            dev->galvo_tail = 0;
            dev->galvo_count = 0;
            sync_emulated_bar0_status(dev);
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        return 0;

    case SURGICAL_IOC_GET_LINK_INFO: {
        struct surgical_fpga_link_info li;
        spin_lock_irqsave(&dev->lock, flags);
        li = dev->link_info;
        spin_unlock_irqrestore(&dev->lock, flags);

        if (copy_to_user((void __user *)arg, &li, sizeof(li)))
            return -EFAULT;
        return 0;
    }

    case SURGICAL_IOC_GET_SILICON_DNA: {
        struct surgical_fpga_silicon_dna dna;
        spin_lock_irqsave(&dev->lock, flags);
        sc_read_silicon_dna(dev, &dna);
        spin_unlock_irqrestore(&dev->lock, flags);

        if (copy_to_user((void __user *)arg, &dna, sizeof(dna)))
            return -EFAULT;
        return 0;
    }

    default:
        return -ENOTTY;
    }
}

static __poll_t surgical_fpga_poll(struct file *filp, struct poll_table_struct *wait) {
    struct surgical_fpga_dev *dev = filp->private_data;
    __poll_t mask = 0;
    unsigned long flags;

    poll_wait(filp, &dev->irq_wait, wait);

    spin_lock_irqsave(&dev->lock, flags);
    if (dev->irq_pending)
        mask |= (EPOLLIN | EPOLLRDNORM);
    spin_unlock_irqrestore(&dev->lock, flags);

    return mask;
}

static ssize_t surgical_fpga_read(struct file *filp, char __user *buf, size_t count, loff_t *f_pos) {
    struct surgical_fpga_dev *dev = filp->private_data;
    uint32_t event = 0;
    unsigned long flags;

    (void)f_pos;
    if (count < sizeof(uint32_t))
        return -EINVAL;

    spin_lock_irqsave(&dev->lock, flags);
    if (!dev->irq_pending && (filp->f_flags & O_NONBLOCK)) {
        spin_unlock_irqrestore(&dev->lock, flags);
        return -EAGAIN;
    }

    while (!dev->irq_pending) {
        spin_unlock_irqrestore(&dev->lock, flags);
        if (wait_event_interruptible(dev->irq_wait, dev->irq_pending != 0))
            return -ERESTARTSYS;
        spin_lock_irqsave(&dev->lock, flags);
    }

    event = dev->irq_pending;
    dev->irq_pending = 0;
    spin_unlock_irqrestore(&dev->lock, flags);

    if (copy_to_user(buf, &event, sizeof(uint32_t)))
        return -EFAULT;

    return sizeof(uint32_t);
}

static const struct file_operations surgical_fops = {
    .owner          = THIS_MODULE,
    .open           = surgical_fpga_open,
    .release        = surgical_fpga_release,
    .mmap           = surgical_fpga_mmap,
    .unlocked_ioctl = surgical_fpga_ioctl,
    .poll           = surgical_fpga_poll,
    .read           = surgical_fpga_read,
};

/* =========================================================================
 * sysfs attributes on /sys/class/surgical_fpga/surgical_fpga0/
 * ========================================================================= */
static ssize_t link_speed_show(struct device *d, struct device_attribute *attr, char *buf) {
    struct surgical_fpga_dev *dev = dev_get_drvdata(d);
    (void)attr;
    return sysfs_emit(buf, "%u.%u GT/s\n", dev->link_info.cur_speed_gts_x10 / 10U,
                      dev->link_info.cur_speed_gts_x10 % 10U);
}
static DEVICE_ATTR_RO(link_speed);

static ssize_t link_width_show(struct device *d, struct device_attribute *attr, char *buf) {
    struct surgical_fpga_dev *dev = dev_get_drvdata(d);
    (void)attr;
    return sysfs_emit(buf, "%u\n", dev->link_info.cur_width);
}
static DEVICE_ATTR_RO(link_width);

static ssize_t link_degraded_show(struct device *d, struct device_attribute *attr, char *buf) {
    struct surgical_fpga_dev *dev = dev_get_drvdata(d);
    (void)attr;
    return sysfs_emit(buf, "%u\n", dev->link_info.degraded);
}
static DEVICE_ATTR_RO(link_degraded);

static ssize_t silicon_dna_show(struct device *d, struct device_attribute *attr, char *buf) {
    struct surgical_fpga_dev *dev = dev_get_drvdata(d);
    struct surgical_fpga_silicon_dna dna;
    unsigned long flags;
    (void)attr;
    spin_lock_irqsave(&dev->lock, flags);
    sc_read_silicon_dna(dev, &dna);
    spin_unlock_irqrestore(&dev->lock, flags);
    return sysfs_emit(buf, "0x%015llx %s\n", (unsigned long long)dna.dna_57,
                      dna.valid ? "valid" : "invalid");
}
static DEVICE_ATTR_RO(silicon_dna);

static struct attribute *surgical_fpga_attrs[] = {
    &dev_attr_link_speed.attr,
    &dev_attr_link_width.attr,
    &dev_attr_link_degraded.attr,
    &dev_attr_silicon_dna.attr,
    NULL,
};
ATTRIBUTE_GROUPS(surgical_fpga);

static int surgical_register_chrdev_node(struct surgical_fpga_dev *dev, struct device *parent) {
    int ret;

    ret = alloc_chrdev_region(&dev->devt, 0, 1, SURGICAL_FPGA_DEV_NAME);
    if (ret < 0)
        return ret;

    cdev_init(&dev->cdev, &surgical_fops);
    dev->cdev.owner = THIS_MODULE;
    ret = cdev_add(&dev->cdev, dev->devt, 1);
    if (ret < 0)
        goto err_unreg;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 4, 0)
    dev->class = class_create("surgical_fpga");
#else
    dev->class = class_create(THIS_MODULE, "surgical_fpga");
#endif
    if (IS_ERR(dev->class)) {
        ret = PTR_ERR(dev->class);
        goto err_cdev;
    }

    dev->device = device_create_with_groups(dev->class, parent, dev->devt, dev,
                                            surgical_fpga_groups, SURGICAL_FPGA_DEV_NAME);
    if (IS_ERR(dev->device)) {
        ret = PTR_ERR(dev->device);
        goto err_class;
    }

    dev->chrdev_ready = true;
    return 0;

err_class:
    class_destroy(dev->class);
err_cdev:
    cdev_del(&dev->cdev);
err_unreg:
    unregister_chrdev_region(dev->devt, 1);
    return ret;
}

static void surgical_unregister_chrdev_node(struct surgical_fpga_dev *dev) {
    if (!dev->chrdev_ready)
        return;
    device_destroy(dev->class, dev->devt);
    class_destroy(dev->class);
    cdev_del(&dev->cdev);
    unregister_chrdev_region(dev->devt, 1);
    dev->chrdev_ready = false;
}

/* =========================================================================
 * Real Linux PCIe Endpoint Probe / Remove (Xilinx Artix-7 0x10EE:0x7024)
 * ========================================================================= */
static const struct pci_device_id surgical_pci_tbl[] = {
    { PCI_DEVICE_SUB(SURGICAL_PCI_VENDOR_XILINX, SURGICAL_PCI_DEVICE_ARTIX7,
                     SURGICAL_PCI_SUBVENDOR_BOGGS, SURGICAL_PCI_SUBDEVICE_SC200) },
    { PCI_DEVICE(SURGICAL_PCI_VENDOR_XILINX, SURGICAL_PCI_DEVICE_ARTIX7) },
    { 0, }
};
MODULE_DEVICE_TABLE(pci, surgical_pci_tbl);

static int surgical_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent) {
    struct surgical_fpga_dev *dev = &g_dev;
    struct surgical_fpga_silicon_dna dna;
    uint32_t magic;
    uint32_t fw_ver;
    int ret;

    (void)ent;
    memset(dev, 0, sizeof(*dev));
    spin_lock_init(&dev->lock);
    init_waitqueue_head(&dev->irq_wait);
    dev->pdev        = pdev;
    dev->is_emulated = false;
    dev->msi_irq     = -1;

    ret = pci_enable_device(pdev);
    if (ret) {
        dev_err(&pdev->dev, "pci_enable_device failed: %d\n", ret);
        return ret;
    }

    /* SC-200 REV 2.2: enforce Gen2 5.0 GT/s x{1,2,4} before claiming any resources */
    ret = sc_check_pcie_link(dev, pdev);
    if (ret)
        goto err_disable;

    ret = pci_request_regions(pdev, "surgical_fpga");
    if (ret) {
        dev_err(&pdev->dev, "pci_request_regions failed: %d\n", ret);
        goto err_disable;
    }

    pci_set_master(pdev);

    ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(64));
    if (ret) {
        ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
        if (ret) {
            dev_err(&pdev->dev, "Failed to configure PCIe DMA mask: %d\n", ret);
            goto err_regions;
        }
    }

    dev->bar0_phys = pci_resource_start(pdev, 0);
    dev->bar0_len  = pci_resource_len(pdev, 0);
    if (!dev->bar0_phys || dev->bar0_len < SURGICAL_FPGA_BAR0_HW_SIZE) {
        dev_err(&pdev->dev, "Invalid PCIe BAR0 resource (len=%llu)\n",
                (unsigned long long)dev->bar0_len);
        ret = -ENODEV;
        goto err_regions;
    }

    dev->bar0_iomem = pci_iomap(pdev, 0, SURGICAL_FPGA_BAR0_HW_SIZE);
    if (!dev->bar0_iomem) {
        dev_err(&pdev->dev, "pci_iomap(BAR0, 4096) failed\n");
        ret = -ENOMEM;
        goto err_regions;
    }

    magic  = sc_bar0_read32(dev, SURGICAL_REG_MAGIC_ID);
    fw_ver = sc_bar0_read32(dev, SURGICAL_REG_FIRMWARE_VERSION);
    if (magic != SURGICAL_FPGA_MAGIC_VAL) {
        dev_err(&pdev->dev, "BAR0 Magic ID mismatch: got 0x%08x, expected 0x%08x\n",
                magic, SURGICAL_FPGA_MAGIC_VAL);
        ret = -ENODEV;
        goto err_iounmap;
    }

    sc_read_silicon_dna(dev, &dna);
    if (dna.valid)
        dev_info(&pdev->dev, "Artix-7 DNA_PORT silicon DNA: 0x%015llx\n",
                 (unsigned long long)dna.dna_57);
    else
        dev_warn(&pdev->dev, "Silicon DNA not valid (REG_SILICON_DNA_HI=0x%08x); DNA_PORT readout pending or bitstream predates REV 2.2\n",
                 dna.dna_hi);

    dev->dma_virt = dma_alloc_coherent(&pdev->dev, SURGICAL_DMA_TOTAL_SIZE,
                                       &dev->dma_handle, GFP_KERNEL);
    if (!dev->dma_virt) {
        dev_err(&pdev->dev, "dma_alloc_coherent(4MB) failed\n");
        ret = -ENOMEM;
        goto err_iounmap;
    }

    ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI | PCI_IRQ_LEGACY);
    if (ret < 0) {
        dev_err(&pdev->dev, "pci_alloc_irq_vectors failed: %d\n", ret);
        goto err_dma;
    }

    dev->msi_irq = pci_irq_vector(pdev, 0);
    ret = request_irq(dev->msi_irq, surgical_fpga_msi_isr, 0,
                      SURGICAL_FPGA_DEV_NAME, dev);
    if (ret) {
        dev_err(&pdev->dev, "request_irq(%d) failed: %d\n", dev->msi_irq, ret);
        dev->msi_irq = -1;
        goto err_irq_vecs;
    }

    hrtimer_init(&dev->dma_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
    dev->dma_timer.function = surgical_dma_timer_cb;
    dev->dma_interval       = ms_to_ktime(5);

    ret = surgical_register_chrdev_node(dev, &pdev->dev);
    if (ret)
        goto err_req_irq;

    pci_set_drvdata(pdev, dev);
    g_pci_device_probed = true;
    dev_info(&pdev->dev,
             "SurgicalCore Artix-7 PCIe Gen2 BAR0 (0x%llx, FW 0x%08x), %u.%u GT/s x%u%s, MSI IRQ %d & 4MB Coherent DMA online\n",
             (unsigned long long)dev->bar0_phys, fw_ver,
             dev->link_info.cur_speed_gts_x10 / 10U, dev->link_info.cur_speed_gts_x10 % 10U,
             dev->link_info.cur_width, dev->link_info.degraded ? " [DEGRADED-OVERRIDE]" : "",
             dev->msi_irq);
    return 0;

err_req_irq:
    hrtimer_cancel(&dev->dma_timer);
    if (dev->msi_irq >= 0)
        free_irq(dev->msi_irq, dev);
err_irq_vecs:
    pci_free_irq_vectors(pdev);
err_dma:
    dma_free_coherent(&pdev->dev, SURGICAL_DMA_TOTAL_SIZE, dev->dma_virt, dev->dma_handle);
err_iounmap:
    pci_iounmap(pdev, dev->bar0_iomem);
err_regions:
    pci_release_regions(pdev);
err_disable:
    pci_disable_device(pdev);
    return ret;
}

static void surgical_pci_remove(struct pci_dev *pdev) {
    struct surgical_fpga_dev *dev = pci_get_drvdata(pdev);
    if (!dev)
        return;

    /* Fail-safe disarm before unmapping BAR0 */
    sc_bar0_write32(dev, SURGICAL_REG_SYSTEM_CONTROL, 0U);
    hrtimer_cancel(&dev->dma_timer);
    surgical_unregister_chrdev_node(dev);

    if (dev->msi_irq >= 0)
        free_irq(dev->msi_irq, dev);
    pci_free_irq_vectors(pdev);
    if (dev->dma_virt)
        dma_free_coherent(&pdev->dev, SURGICAL_DMA_TOTAL_SIZE, dev->dma_virt, dev->dma_handle);
    if (dev->bar0_iomem)
        pci_iounmap(pdev, dev->bar0_iomem);
    pci_release_regions(pdev);
    pci_disable_device(pdev);
    g_pci_device_probed = false;
}

static struct pci_driver surgical_pci_driver = {
    .name     = "surgical_fpga_pci",
    .id_table = surgical_pci_tbl,
    .probe    = surgical_pci_probe,
    .remove   = surgical_pci_remove,
};

/* =========================================================================
 * Explicit CI Emulation Fallback (ONLY when emulate_without_hw=1 & no PCIe)
 * ========================================================================= */
static int surgical_init_emulated_fallback(struct surgical_fpga_dev *dev) {
    uint32_t *regs;
    int ret;

    memset(dev, 0, sizeof(*dev));
    spin_lock_init(&dev->lock);
    init_waitqueue_head(&dev->irq_wait);
    dev->is_emulated = true;
    dev->is_cleared  = 1;

    dev->bar0_order = get_order(SURGICAL_FPGA_BAR0_SIZE);
    dev->bar0_pages = alloc_pages(GFP_KERNEL | __GFP_ZERO, dev->bar0_order);
    if (!dev->bar0_pages)
        return -ENOMEM;
    dev->bar0_virt = page_address(dev->bar0_pages);

    dev->dma_order = get_order(SURGICAL_DMA_TOTAL_SIZE);
    dev->dma_pages = alloc_pages(GFP_KERNEL | __GFP_ZERO | __GFP_COMP, dev->dma_order);
    if (!dev->dma_pages) {
        __free_pages(dev->bar0_pages, dev->bar0_order);
        return -ENOMEM;
    }
    dev->dma_virt = page_address(dev->dma_pages);

    hrtimer_init(&dev->dma_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
    dev->dma_timer.function = surgical_dma_timer_cb;
    dev->dma_interval       = ms_to_ktime(5);

    regs = (uint32_t *)dev->bar0_virt;
    regs[SURGICAL_REG_MAGIC_ID / 4]            = SURGICAL_FPGA_MAGIC_VAL;
    regs[SURGICAL_REG_FIRMWARE_VERSION / 4]    = SURGICAL_FPGA_FW_VER_VAL;
    regs[SURGICAL_REG_PNEUMATIC_CH0_MMHG / 4]  = 260U;
    regs[SURGICAL_REG_PNEUMATIC_CH1_MMHG / 4]  = 252U;
    regs[SURGICAL_REG_PNEUMATIC_CH2_MMHG / 4]  = 248U;
    regs[SURGICAL_REG_PNEUMATIC_CH3_MMHG / 4]  = 256U;
    regs[SURGICAL_REG_DRY_PURGE_MLPM / 4]      = 1400U;
    regs[SURGICAL_REG_MOTION_LIMIT_UM / 4]     = 100U;
    regs[SURGICAL_REG_MANIFOLD_VENT_ALLOW / 4] = 1U;
    regs[SURGICAL_REG_MIN_SDF_UM / 4]          = 10000U;
    regs[SURGICAL_REG_ACTIVE_PHY_MASK / 4]     = 0x0000003FU;
    regs[SURGICAL_REG_SILICON_DNA_LO / 4]      = (uint32_t)(SURGICAL_DNA_SIMULATION_57 & 0xFFFFFFFFULL);
    regs[SURGICAL_REG_SILICON_DNA_HI / 4]      = (uint32_t)((SURGICAL_DNA_SIMULATION_57 >> 32) & SURGICAL_DNA_HI_MASK) |
                                                 SURGICAL_DNA_HI_VALID_BIT;
    sc_fill_emulated_link_info(dev);
    sync_emulated_bar0_status(dev);

    ret = surgical_register_chrdev_node(dev, NULL);
    if (ret) {
        __free_pages(dev->dma_pages, dev->dma_order);
        __free_pages(dev->bar0_pages, dev->bar0_order);
        return ret;
    }

    pr_warn("surgical_fpga: Running in CI EMULATION FALLBACK mode (emulate_without_hw=1, no PCIe silicon)\n");
    return 0;
}

static int __init surgical_fpga_init(void) {
    int ret = pci_register_driver(&surgical_pci_driver);
    if (ret)
        return ret;
    g_pci_driver_registered = true;

    if (!g_pci_device_probed && emulate_without_hw) {
        ret = surgical_init_emulated_fallback(&g_dev);
        if (ret) {
            pci_unregister_driver(&surgical_pci_driver);
            g_pci_driver_registered = false;
            return ret;
        }
    }
    return 0;
}

static void __exit surgical_fpga_exit(void) {
    if (g_dev.is_emulated && g_dev.chrdev_ready) {
        hrtimer_cancel(&g_dev.dma_timer);
        surgical_unregister_chrdev_node(&g_dev);
        if (g_dev.dma_pages)
            __free_pages(g_dev.dma_pages, g_dev.dma_order);
        if (g_dev.bar0_pages)
            __free_pages(g_dev.bar0_pages, g_dev.bar0_order);
    }
    if (g_pci_driver_registered)
        pci_unregister_driver(&surgical_pci_driver);
}

module_init(surgical_fpga_init);
module_exit(surgical_fpga_exit);
