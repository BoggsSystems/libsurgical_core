// SPDX-License-Identifier: MIT
/*
 * SmartMohs Medical Robotics - Linux Kernel FPGA Character Device Driver
 * Target: AMD Zynq UltraScale+ PCIe / AXI Bus Emulation
 * Provides mmap() BAR0 window, 4MB DMA circular ring buffer, atomic ioctl()
 * safety controls, and poll() MSI-X interrupts.
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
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

#include "surgical_fpga_uapi.h"

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("SmartMohs Medical Systems");
MODULE_DESCRIPTION("SmartMohs FPGA PCIe BAR0 & DMA Driver with mmap and ioctl interlocks");
MODULE_VERSION("1.1.0");

struct smart_surgical_dev {
    dev_t devt;
    struct cdev cdev;
    struct class *class;
    struct device *device;

    // BAR0 Control Registers
    struct page *bar0_pages;
    unsigned int bar0_order;
    void *bar0_virt;

    // PCIe DMA Ring Buffer (4 MB)
    struct page *dma_pages;
    unsigned int dma_order;
    void *dma_virt;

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

    // Galvo Hardware FIFO Queue & Crater Depth Tracking
    struct surgical_galvo_cmd galvo_fifo[SURGICAL_GALVO_QUEUE_CAPACITY];
    uint32_t galvo_head;
    uint32_t galvo_tail;
    uint32_t galvo_count;
    uint32_t executed_galvo_cmds;
    uint32_t crater_depth_um;
    uint32_t energy_delivered_uj;
    uint32_t vaporized_voxels;
};

static struct smart_surgical_dev g_dev;

static inline void sync_bar0_status(struct smart_surgical_dev *dev) {
    uint32_t *regs = (uint32_t *)dev->bar0_virt;
    regs[SURGICAL_REG_SHUTTER_STATE / 4] = dev->shutter_state;
    regs[SURGICAL_REG_INTERLOCK_CAUSE / 4] = dev->interlock_cause;
    regs[SURGICAL_REG_ESTOP_STATE / 4] = (dev->interlock_cause == 1) ? 0 : 1;
    regs[SURGICAL_REG_STATUS_FLAGS / 4] = 0x1 | (dev->is_cleared ? 0x4 : 0x0) | (dev->shutter_state == 2 ? 0x2 : 0x0);
    regs[SURGICAL_REG_GALVO_QUEUE_HEAD / 4] = dev->galvo_head;
    regs[SURGICAL_REG_GALVO_QUEUE_TAIL / 4] = dev->galvo_tail;
    regs[SURGICAL_REG_CRATER_DEPTH_UM / 4] = dev->crater_depth_um;
    regs[SURGICAL_REG_ENERGY_DELIVERED_UJ / 4] = dev->energy_delivered_uj;
    regs[SURGICAL_REG_VAPORIZED_VOXELS / 4] = dev->vaporized_voxels;
}

static enum hrtimer_restart surgical_dma_timer_cb(struct hrtimer *timer) {
    struct smart_surgical_dev *dev = container_of(timer, struct smart_surgical_dev, dma_timer);
    unsigned long flags;
    uint16_t *slot_buf;
    uint32_t slot;
    uint64_t now_ns = ktime_get_ns();
    int a, p;

    spin_lock_irqsave(&dev->lock, flags);
    if (!dev->dma_active) {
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

    // Synthesize realistic OCT interferogram fringes:
    // 512 A-scans * 1024 depth samples (uint16)
    // Carrier wave with spatial decay imitating tissue backscattering
    for (a = 0; a < 512; a++) {
        uint16_t *line = slot_buf + (a * 1024);
        for (p = 0; p < 1024; p++) {
            uint32_t carrier = (p * 32 * 256) / 1024;
            uint16_t envelope = (p < 512) ? (28000 - p * 35) : 8000;
            line[p] = envelope + ((carrier & 0x80) ? 6000 : 0);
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
    filp->private_data = &g_dev;
    pr_info("surgical_fpga: Device opened by PID %d (%s)\n", current->pid, current->comm);
    return 0;
}

static int surgical_fpga_release(struct inode *inode, struct file *filp) {
    struct smart_surgical_dev *dev = filp->private_data;
    unsigned long flags;

    spin_lock_irqsave(&dev->lock, flags);
    dev->shutter_state = 0; // DROPPED_SAFE
    dev->dma_active = false;
    sync_bar0_status(dev);
    spin_unlock_irqrestore(&dev->lock, flags);

    hrtimer_cancel(&dev->dma_timer);
    pr_info("surgical_fpga: Device closed by PID %d - Safe-dropped & DMA stopped\n", current->pid);
    return 0;
}

static int surgical_fpga_mmap(struct file *filp, struct vm_area_struct *vma) {
    struct smart_surgical_dev *dev = filp->private_data;
    unsigned long size = vma->vm_end - vma->vm_start;
    unsigned long pgoff = vma->vm_pgoff;
    unsigned long pfn;
    int ret;

    vma->vm_page_prot = pgprot_device(vma->vm_page_prot);

    if (pgoff == 0) {
        // PCIe BAR0 Register Window (64 KB)
        if (size > SURGICAL_FPGA_BAR0_SIZE) {
            pr_warn("surgical_fpga: mmap size 0x%lx exceeds BAR0 size 0x%x\n", size, SURGICAL_FPGA_BAR0_SIZE);
            return -EINVAL;
        }
        pfn = page_to_pfn(dev->bar0_pages);
        ret = remap_pfn_range(vma, vma->vm_start, pfn, size, vma->vm_page_prot);
        if (ret) return ret;
        pr_info("surgical_fpga: mmap BAR0 (0x%lx bytes) mapped at 0x%lx\n", size, vma->vm_start);
        return 0;
    } else if (pgoff == (SURGICAL_DMA_MMAP_OFFSET >> PAGE_SHIFT)) {
        // PCIe DMA Circular Ring Buffer (4 MB)
        if (size > SURGICAL_DMA_TOTAL_SIZE) {
            pr_warn("surgical_fpga: mmap size 0x%lx exceeds DMA total size 0x%x\n", size, SURGICAL_DMA_TOTAL_SIZE);
            return -EINVAL;
        }
        pfn = page_to_pfn(dev->dma_pages);
        ret = remap_pfn_range(vma, vma->vm_start, pfn, size, vma->vm_page_prot);
        if (ret) return ret;
        pr_info("surgical_fpga: mmap DMA ring buffer (0x%lx bytes) mapped at 0x%lx\n", size, vma->vm_start);
        return 0;
    }

    pr_warn("surgical_fpga: Unknown mmap offset 0x%lx\n", pgoff << PAGE_SHIFT);
    return -EINVAL;
}

static long surgical_fpga_ioctl(struct file *filp, unsigned int cmd, unsigned long arg) {
    struct smart_surgical_dev *dev = filp->private_data;
    unsigned long flags;
    int ret = 0;

    switch (cmd) {
    case SURGICAL_IOC_ARM_LASER:
        spin_lock_irqsave(&dev->lock, flags);
        if (!dev->is_cleared || dev->interlock_cause != 0) {
            spin_unlock_irqrestore(&dev->lock, flags);
            pr_warn("surgical_fpga: Cannot arm laser - Interlock active (cause=%u)\n", dev->interlock_cause);
            return -EPERM;
        }
        dev->shutter_state = 1; // ARMED
        sync_bar0_status(dev);
        spin_unlock_irqrestore(&dev->lock, flags);
        pr_info("surgical_fpga: Laser ARMED by userspace ioctl\n");
        break;

    case SURGICAL_IOC_DROP_LASER:
        spin_lock_irqsave(&dev->lock, flags);
        dev->shutter_state = 0; // DROPPED_SAFE
        sync_bar0_status(dev);
        spin_unlock_irqrestore(&dev->lock, flags);
        pr_info("surgical_fpga: Laser DROPPED to safe state by ioctl\n");
        break;

    case SURGICAL_IOC_FEED_WATCHDOG: {
        uint64_t ts = 0;
        if (copy_from_user(&ts, (void __user *)arg, sizeof(ts))) {
            return -EFAULT;
        }
        spin_lock_irqsave(&dev->lock, flags);
        dev->last_heartbeat_ns = ts;
        {
            uint32_t *regs = (uint32_t *)dev->bar0_virt;
            regs[SURGICAL_REG_WATCHDOG_HEARTBEAT / 4] = (uint32_t)(ts & 0xFFFFFFFF);
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        break;
    }

    case SURGICAL_IOC_TRIGGER_ESTOP: {
        uint32_t cause = 1; // Default E_STOP_BUTTON
        if (arg) {
            if (copy_from_user(&cause, (void __user *)arg, sizeof(cause))) {
                return -EFAULT;
            }
        }
        spin_lock_irqsave(&dev->lock, flags);
        dev->shutter_state = 3; // FAULT_TRIPPED
        dev->interlock_cause = cause;
        dev->is_cleared = 0;
        dev->irq_pending |= SURGICAL_IRQ_ESTOP_TRIP;
        dev->irq_count++;
        sync_bar0_status(dev);
        wake_up_interruptible(&dev->irq_wait);
        spin_unlock_irqrestore(&dev->lock, flags);
        pr_warn("surgical_fpga: E-STOP / INTERLOCK TRIPPED! Cause=%u\n", cause);
        break;
    }

    case SURGICAL_IOC_RESET_INTERLOCK:
        spin_lock_irqsave(&dev->lock, flags);
        dev->shutter_state = 0; // DROPPED_SAFE
        dev->interlock_cause = 0; // NONE
        dev->is_cleared = 1;
        sync_bar0_status(dev);
        spin_unlock_irqrestore(&dev->lock, flags);
        pr_info("surgical_fpga: Interlocks manually RESET and CLEARED\n");
        break;

    case SURGICAL_IOC_GET_STATUS: {
        struct surgical_driver_status status = {0};
        spin_lock_irqsave(&dev->lock, flags);
        status.is_cleared = dev->is_cleared;
        status.shutter_state = dev->shutter_state;
        status.active_fault = dev->interlock_cause;
        status.last_heartbeat_timestamp_ns = dev->last_heartbeat_ns;
        status.queue_pending_commands = 0;
        status.irq_count = dev->irq_count;
        spin_unlock_irqrestore(&dev->lock, flags);

        if (copy_to_user((void __user *)arg, &status, sizeof(status))) {
            return -EFAULT;
        }
        break;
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
            pr_info("surgical_fpga: PCIe DMA started (5ms B-scan period, ~102,400 A-scans/sec)\n");
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        break;

    case SURGICAL_IOC_DMA_STOP:
        spin_lock_irqsave(&dev->lock, flags);
        dev->dma_active = false;
        spin_unlock_irqrestore(&dev->lock, flags);
        hrtimer_cancel(&dev->dma_timer);
        pr_info("surgical_fpga: PCIe DMA stream stopped\n");
        break;

    case SURGICAL_IOC_DMA_GET_FRAME: {
        struct surgical_dma_frame_info info = {0};
        spin_lock_irqsave(&dev->lock, flags);
        if (dev->dma_slots_in_use == 0) {
            spin_unlock_irqrestore(&dev->lock, flags);
            return -EAGAIN;
        }
        info.slot_index = dev->dma_tail_slot;
        info.frame_index = dev->dma_slot_frame_indices[dev->dma_tail_slot];
        info.timestamp_ns = dev->dma_slot_timestamps[dev->dma_tail_slot];
        info.line_count = 512;
        info.pixels_per_line = 1024;
        info.dropped_frames = dev->dma_dropped_count;
        spin_unlock_irqrestore(&dev->lock, flags);

        if (copy_to_user((void __user *)arg, &info, sizeof(info))) {
            return -EFAULT;
        }
        break;
    }

    case SURGICAL_IOC_DMA_RELEASE_FRAME: {
        uint32_t slot = 0;
        if (copy_from_user(&slot, (void __user *)arg, sizeof(slot))) {
            return -EFAULT;
        }
        spin_lock_irqsave(&dev->lock, flags);
        if (dev->dma_slots_in_use > 0 && slot == dev->dma_tail_slot) {
            dev->dma_tail_slot = (dev->dma_tail_slot + 1) % SURGICAL_DMA_RING_SLOTS;
            dev->dma_slots_in_use--;
        }
        spin_unlock_irqrestore(&dev->lock, flags);
        break;
    }

    case SURGICAL_IOC_SUBMIT_GALVO_BURST: {
        struct surgical_galvo_burst burst;
        uint32_t i;
        if (copy_from_user(&burst, (void __user *)arg, sizeof(burst))) {
            return -EFAULT;
        }
        if (burst.count > 256) {
            return -EINVAL;
        }

        spin_lock_irqsave(&dev->lock, flags);
        // Interlock check: if safety interlock is not cleared or fault tripped, disallow firing
        if (!dev->is_cleared || dev->interlock_cause != 0) {
            spin_unlock_irqrestore(&dev->lock, flags);
            return -EPERM;
        }

        for (i = 0; i < burst.count; i++) {
            struct surgical_galvo_cmd cmd = burst.commands[i];
            dev->galvo_fifo[dev->galvo_head] = cmd;
            dev->galvo_head = (dev->galvo_head + 1) % SURGICAL_GALVO_QUEUE_CAPACITY;
            dev->galvo_count++;

            // Hardware execution & crater depth logging
            if (cmd.laser_gate) {
                dev->energy_delivered_uj += 2; // ~2.5 uJ
                dev->vaporized_voxels += 1;
                if (dev->crater_depth_um < 3000) {
                    dev->crater_depth_um += 1; // ~1.2 um per pulse
                }
            }
            dev->galvo_tail = (dev->galvo_tail + 1) % SURGICAL_GALVO_QUEUE_CAPACITY;
            dev->galvo_count--;
            dev->executed_galvo_cmds++;
        }
        sync_bar0_status(dev);
        spin_unlock_irqrestore(&dev->lock, flags);
        break;
    }

    case SURGICAL_IOC_GET_CRATER_TELEMETRY: {
        struct surgical_crater_telemetry telem = {0};
        spin_lock_irqsave(&dev->lock, flags);
        telem.crater_depth_um = dev->crater_depth_um;
        telem.energy_delivered_uj = dev->energy_delivered_uj;
        telem.vaporized_voxels = dev->vaporized_voxels;
        telem.executed_commands = dev->executed_galvo_cmds;
        telem.queue_depth = dev->galvo_count;
        spin_unlock_irqrestore(&dev->lock, flags);

        if (copy_to_user((void __user *)arg, &telem, sizeof(telem))) {
            return -EFAULT;
        }
        break;
    }

    case SURGICAL_IOC_CLEAR_GALVO_QUEUE: {
        spin_lock_irqsave(&dev->lock, flags);
        dev->galvo_head = 0;
        dev->galvo_tail = 0;
        dev->galvo_count = 0;
        sync_bar0_status(dev);
        spin_unlock_irqrestore(&dev->lock, flags);
        break;
    }

    default:
        pr_warn("surgical_fpga: Unknown ioctl 0x%x\n", cmd);
        ret = -ENOTTY;
        break;
    }

    return ret;
}

static __poll_t surgical_fpga_poll(struct file *filp, struct poll_table_struct *wait) {
    struct smart_surgical_dev *dev = filp->private_data;
    __poll_t mask = 0;
    unsigned long flags;

    poll_wait(filp, &dev->irq_wait, wait);

    spin_lock_irqsave(&dev->lock, flags);
    if (dev->irq_pending) {
        mask |= (EPOLLIN | EPOLLRDNORM);
    }
    spin_unlock_irqrestore(&dev->lock, flags);

    return mask;
}

static ssize_t surgical_fpga_read(struct file *filp, char __user *buf, size_t count, loff_t *f_pos) {
    struct smart_surgical_dev *dev = filp->private_data;
    uint32_t event = 0;
    unsigned long flags;

    if (count < sizeof(uint32_t)) return -EINVAL;

    spin_lock_irqsave(&dev->lock, flags);
    if (!dev->irq_pending && (filp->f_flags & O_NONBLOCK)) {
        spin_unlock_irqrestore(&dev->lock, flags);
        return -EAGAIN;
    }

    while (!dev->irq_pending) {
        spin_unlock_irqrestore(&dev->lock, flags);
        if (wait_event_interruptible(dev->irq_wait, dev->irq_pending != 0)) {
            return -ERESTARTSYS;
        }
        spin_lock_irqsave(&dev->lock, flags);
    }

    event = dev->irq_pending;
    dev->irq_pending = 0; // Consume event
    spin_unlock_irqrestore(&dev->lock, flags);

    if (copy_to_user(buf, &event, sizeof(uint32_t))) {
        return -EFAULT;
    }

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

static int __init surgical_fpga_init(void) {
    int ret;
    uint32_t *regs;

    pr_info("surgical_fpga: Initializing SmartMohs FPGA driver with 4MB DMA Ring...\n");

    spin_lock_init(&g_dev.lock);
    init_waitqueue_head(&g_dev.irq_wait);
    g_dev.is_cleared = 1;
    g_dev.shutter_state = 0;
    g_dev.interlock_cause = 0;

    // 1. Allocate page-aligned BAR0 window (64 KB)
    g_dev.bar0_order = get_order(SURGICAL_FPGA_BAR0_SIZE);
    g_dev.bar0_pages = alloc_pages(GFP_KERNEL | __GFP_ZERO, g_dev.bar0_order);
    if (!g_dev.bar0_pages) {
        pr_err("surgical_fpga: Failed to allocate BAR0 memory\n");
        return -ENOMEM;
    }
    g_dev.bar0_virt = page_address(g_dev.bar0_pages);

    // 2. Allocate contiguous PCIe DMA Ring Buffer (4 MB = 4 slots * 1 MB)
    g_dev.dma_order = get_order(SURGICAL_DMA_TOTAL_SIZE);
    g_dev.dma_pages = alloc_pages(GFP_KERNEL | __GFP_ZERO | __GFP_COMP, g_dev.dma_order);
    if (!g_dev.dma_pages) {
        pr_err("surgical_fpga: Failed to allocate 4MB DMA buffer memory\n");
        __free_pages(g_dev.bar0_pages, g_dev.bar0_order);
        return -ENOMEM;
    }
    g_dev.dma_virt = page_address(g_dev.dma_pages);

    // Initialize DMA hrtimer: 5 ms per B-scan (~200 B-scans/sec = 102,400 A-scans/sec)
    hrtimer_init(&g_dev.dma_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
    g_dev.dma_timer.function = surgical_dma_timer_cb;
    g_dev.dma_interval = ms_to_ktime(5);

    // Initialize register values
    regs = (uint32_t *)g_dev.bar0_virt;
    regs[SURGICAL_REG_MAGIC_ID / 4] = SURGICAL_FPGA_MAGIC_VAL;
    regs[SURGICAL_REG_FIRMWARE_VERSION / 4] = SURGICAL_FPGA_FW_VER_VAL;
    sync_bar0_status(&g_dev);

    // Dynamic major/minor allocation
    ret = alloc_chrdev_region(&g_dev.devt, 0, 1, SURGICAL_FPGA_DEV_NAME);
    if (ret < 0) {
        pr_err("surgical_fpga: alloc_chrdev_region failed: %d\n", ret);
        goto free_dma;
    }

    cdev_init(&g_dev.cdev, &surgical_fops);
    g_dev.cdev.owner = THIS_MODULE;
    ret = cdev_add(&g_dev.cdev, g_dev.devt, 1);
    if (ret < 0) {
        pr_err("surgical_fpga: cdev_add failed: %d\n", ret);
        goto unregister_chrdev;
    }

    // Kernel 6.4+ class_create takes 1 argument
    g_dev.class = class_create("surgical_fpga");
    if (IS_ERR(g_dev.class)) {
        ret = PTR_ERR(g_dev.class);
        pr_err("surgical_fpga: class_create failed: %d\n", ret);
        goto del_cdev;
    }

    g_dev.device = device_create(g_dev.class, NULL, g_dev.devt, NULL, SURGICAL_FPGA_DEV_NAME);
    if (IS_ERR(g_dev.device)) {
        ret = PTR_ERR(g_dev.device);
        pr_err("surgical_fpga: device_create failed: %d\n", ret);
        goto destroy_class;
    }

    pr_info("surgical_fpga: Loaded successfully with 4MB DMA ring. Node: /dev/%s\n", SURGICAL_FPGA_DEV_NAME);
    return 0;

destroy_class:
    class_destroy(g_dev.class);
del_cdev:
    cdev_del(&g_dev.cdev);
unregister_chrdev:
    unregister_chrdev_region(g_dev.devt, 1);
free_dma:
    __free_pages(g_dev.dma_pages, g_dev.dma_order);
    __free_pages(g_dev.bar0_pages, g_dev.bar0_order);
    return ret;
}

static void __exit surgical_fpga_exit(void) {
    pr_info("surgical_fpga: Unloading SmartMohs FPGA driver...\n");

    hrtimer_cancel(&g_dev.dma_timer);
    device_destroy(g_dev.class, g_dev.devt);
    class_destroy(g_dev.class);
    cdev_del(&g_dev.cdev);
    unregister_chrdev_region(g_dev.devt, 1);
    __free_pages(g_dev.dma_pages, g_dev.dma_order);
    __free_pages(g_dev.bar0_pages, g_dev.bar0_order);

    pr_info("surgical_fpga: Driver and 4MB DMA ring unloaded cleanly.\n");
}

module_init(surgical_fpga_init);
module_exit(surgical_fpga_exit);
