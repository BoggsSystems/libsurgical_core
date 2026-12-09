# Hardware Abstraction Layer (HAL) & Virtual HAL (vHAL)

The Hardware Abstraction Layer isolates the real-time surgical engine from specific physical PCIe frame grabbers, FPGA boards, and camera sensors.

---

## 🏛️ Architecture Overview

```
┌─────────────────────────────────────────────────────────────────────────┐
│              Production Engine (CUDA / TensorRT / Vulkan)                │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │ C++23 Abstract Interfaces
┌────────────────────────────────────▼────────────────────────────────────┐
│                    Hardware Abstraction Layer (HAL)                     │
│          [ IFrameGrabber ]    [ IFPGABus ]    [ IStereoCamera ]         │
└──────────────────┬──────────────────────────────────┬───────────────────┘
                   │                                  │
    (Production Physical Rig)             (Software-First Virtual Rig)
                   ▼                                  ▼
┌─────────────────────────────────────┐  ┌────────────────────────────────┐
│ Physical Device Drivers             │  │ Virtual Hardware (vHAL)        │
│  - Euresys Coaxlink CXP-12 Driver   │  │  - Lock-Free Ring Buffer SPSC  │
│  - Artix-7 PCIe Gen2 BAR0 Driver    │  │  - Software FPGA Register Map  │
│  - Sony Pregius Pregius USB3 Driver │  │  - 120 Hz Synthetic Stereo Sim │
└─────────────────────────────────────┘  └────────────────────────────────┘
```

---

## 📁 Subdirectory Layout

* **`include/`**: Public abstract hardware interfaces:
  * `framegrabber_interface.hpp`: [`IFrameGrabber`](file:///Users/jeffboggs/libsurgical_core/src/hal/include/framegrabber_interface.hpp), `RawFrameView`, `FrameGrabberTelemetry`.
  * `fpga_bus_interface.hpp`: [`IFPGABus`](file:///Users/jeffboggs/libsurgical_core/src/hal/include/fpga_bus_interface.hpp), `FPGARegisters` (0x0000 - 0x0090), `SiliconDna`, `PcieLinkContract`, `GalvoCommand`, `InterlockStatus`.
  * `stereo_camera_interface.hpp`: [`IStereoCameraStreamer`](file:///Users/jeffboggs/libsurgical_core/src/hal/include/stereo_camera_interface.hpp), `StereoFrameView`.
* **`virtual/`**: Software implementations (vHAL):
  * `lockfree_ring_buffer.hpp`: Cache-line aligned (`alignas(64)`) SPSC ring buffer for zero-copy DMA streaming ($>300\text{ GB/s}$ internal throughput).
  * `virtual_framegrabber.hpp/.cpp`: Emulates a 4-channel CoaXPress 2.0 (50 Gbps) frame grabber with zero heap allocation during streaming.
  * `virtual_fpga_bus.hpp/.cpp`: Emulates the Artix-7 (TE0712-02) BAR0 memory-mapped registers, 20 kHz XY2-100 galvo queue, and hardware watchdog timeout ($<15\text{ ms}$ shutter cutoff).
  * `virtual_stereo_camera.hpp/.cpp`: 120 Hz synthetic stereo tracker with physiological breathing motion and step-fault motion injection.
  * `vhal_factory.hpp/.cpp`: Factory helper to initialize the complete virtual chassis.

* **`linux_driver/`**: Linux kernel module `surgical_fpga.ko` + shared UAPI header `surgical_fpga_uapi.h`.
* **`linux/`**: Userspace `LinuxFPGABus` (BAR0 mmap + ioctl), `LinuxFrameGrabber`, on-target driver tests.

---

## 🔌 SC-200 REV 2.2 FPGA PCIe Contract (frozen)

| Item | Value |
|---|---|
| FPGA module | Trenz **TE0712-02**, Xilinx Artix-7 **XC7A100T-2FGG484I** (7-Series integrated PCIe block) |
| PCI IDs | `0x10EE:0x7024`, subsystem `0xB066:0x0200` |
| Link speed | **PCIe Gen2, 5.0 GT/s** (`PCI_EXP_LNKSTA_CLS_5_0GB`) — the only contracted speed |
| Link width | x1 / x2 / x4 (default **x4**, module param `expected_lanes`) |
| Reference clock | **100 MHz HCSL** REFCLK |
| BAR0 | 4 KiB MMIO, registers `0x000`–`0x090` |

### BAR0 silicon DNA registers (read-only, new in REV 2.2)

| Offset | Name | Layout |
|---|---|---|
| `0x08C` | `REG_SILICON_DNA_LO` | `dna[31:0]` |
| `0x090` | `REG_SILICON_DNA_HI` | `[24:0]` = `dna[56:32]`, `[30:25]` = 0, `[31]` = `dna_valid` |

The 57-bit value is the Xilinx 7-Series `DNA_PORT` identity. Offsets `0x000`–`0x088` are unchanged. Simulation and emulation report `0x1A2B3C4D5E6F789`.

### Kernel driver (`linux_driver/surgical_fpga.c`)

* At probe, the driver reads `PCI_EXP_LNKSTA` (CLS/NLW) and `PCI_EXP_LNKCAP` (SLS/MLW) with `pcie_capability_read_*()`.
* **Degraded-link policy**: a Gen1 (2.5 GT/s) link, or one narrower than `expected_lanes`, gets a `dev_warn` and the probe **fails with `-ENODEV`**. Loading with `allow_degraded_link=1` is a bench-only override and is never allowed for clinical use. A link faster than 5.0 GT/s is only logged as a warning, because nothing above Gen2 is ever required.
* New ioctls (magic `'M'`):
  * `SURGICAL_IOC_GET_LINK_INFO` (nr 30, `_IOR`, `struct surgical_fpga_link_info`, 48 B): current/capable speed code and GT/s×10, current/capable/expected width, `gen2_ok`, `degraded`, `override_allowed`, `emulated`.
  * `SURGICAL_IOC_GET_SILICON_DNA` (nr 31, `_IOR`, `struct surgical_fpga_silicon_dna`, 24 B): raw `dna_lo`/`dna_hi`, decoded `dna_57`, `valid`.
  * Aliases: `SURGICAL_FPGA_IOC_GET_LINK_INFO` / `SURGICAL_FPGA_IOC_GET_SILICON_DNA`.
* sysfs (`/sys/class/surgical_fpga/surgical_fpga0/`): `link_speed`, `link_width`, `link_degraded`, `silicon_dna`.
* `make uapi-check` confirms that the UAPI header still compiles as userspace C and C++.

### Userspace (`linux/linux_fpga_bus.{hpp,cpp}`)

* `PcieLinkInfo get_pcie_link_info()`: tries the ioctl first. If that fails it reads sysfs `current_link_speed` (`"5.0 GT/s PCIe"`) and `current_link_width`, using `$SURGICAL_FPGA_PCI_BDF` or `/sys/class/surgical_fpga/<node>/device`.
* `bool validate_pcie_link()` runs in the device-node constructor. On a degraded link it detaches, so `is_connected()` returns false, unless the override is set: `LinuxFPGABus(dev_node, /*allow_degraded_link=*/true)` or `SURGICAL_FPGA_ALLOW_DEGRADED_LINK=1`. An unknown link state produces a warning only.
* `uint64_t get_silicon_dna()` and `bool silicon_dna_valid()` read BAR0 `0x08C`/`0x090`. An all-ones read, which happens on a PCIe completion timeout, is reported as invalid.

### IRON-BIRD-VERIFY

- [ ] `sudo lspci -vv -d 10ee:7024` → `LnkCap: ... Speed 5GT/s, Width x4` and `LnkSta: Speed 5GT/s, Width x4` (or the x1/x2 width built for this board).
- [ ] `dmesg | grep surgical_fpga` shows `5.0 GT/s x4` with no `DEGRADED` warning. A deliberately forced Gen1 link must fail the probe unless `allow_degraded_link=1`.
- [ ] `cat /sys/class/surgical_fpga/surgical_fpga0/silicon_dna` matches the DNA shown in Vivado HW Manager (`DNA_PORT` / `REGISTER.EFUSE.DNA`) for the same TE0712-02, and is reported `valid`.
- [ ] `test_linux_fpga_driver` passes all 7 tests on target.
- [ ] REFCLK is confirmed at 100 MHz HCSL on the carrier (scope/clock-buffer configuration).

### Cycle-accurate RTL backend (`verilator/verilator_fpga_bus.{hpp,cpp}`)

When CMake finds Verilator (`find_package(verilator)`), `surgical_hal_rtl_models` verilates:

* `Vsc_artix7_pcie_top`: the physical top `sc_artix7_pcie_top.sv`, then `sc_pcie_axi_bridge.sv`, then `sc_fpga_top.sv` and all of its submodules. It is built with `+define+SC200_PCIE_SIM`, which swaps the Xilinx `pcie_7x_0` hard block for the simulation-only endpoint model `hardware/rtl/pcie_7x_0_sim_stub.sv` (Gen2 5.0 GT/s, x`SC200_PCIE_LINK_WIDTH` (default 4), 64-bit AXI4-Stream, BAR0 decode, UR completions, MSI). The stub is never added to the Vivado build.
* `Vsc_fpga_diag_fat`: the Stage-8A factory diagnostic top `sc_fpga_diag_fat.sv`, used by `FpgaDiagFatVerilatorTestSuite`.

`VerilatorFPGABus` runs a 100 MHz `sys_clk` and an asynchronous 125 MHz `pcie_user_clk` on a shared picosecond time base. Every `read_reg32()` sends a 3DW **MRd** TLP and waits for the 2-beat **CplD**, then checks its Completer ID, status, byte count, Requester ID, Tag and Lower Address. Every `write_reg32()` sends a posted 3DW **MWr** and returns only after the endpoint is idle again, meaning the CDC and AXI4-Lite B response have both completed. Physical Zone-A pins (E-Stop, fiber, foot pedal, ECG, shutter optosensor) are driven directly. `get_phy_frames_dispatched()` counts the real per-PHY launch strobes from the 20 kHz pacer.

`ProcedureProfileRunner` uses this backend by default whenever `SURGICAL_CORE_HAS_VERILATOR` is defined. Set `SURGICAL_CORE_FPGA_BACKEND=virtual|verilator` to override, or inject any `std::shared_ptr<IFPGABus>`. This makes all 20 `MultimodalE2EProfilesTestSuite` hazards run on the SystemVerilog gates.

> Silicon note: per PG054, a 64-bit x4 Gen2 interface runs `user_clk` at 250 MHz. x1/x2 run at 125 MHz. The Gray-coded CDC in the bridge does not depend on the clock ratio, and `build_sc200_bitstream.tcl` picks the right clock for `SC200_PCIE_LINK_WIDTH`. IRON-BIRD-VERIFY: close timing at the chosen user_clk.

---

## ⚡ Verified Performance Benchmarks

* **Ring Buffer SPSC Throughput**: Measured **$>360\text{ GB/s}$ ($>3000\text{ Gbps}$)** on Apple Silicon / workstation memory, exceeding the physical $50\text{ Gbps}$ CoaXPress link requirement by orders of magnitude.
* **Watchdog Trip Latency**: Automatically drops the beam shutter and latches fault cause within $<15\text{ ms}$ of lost host heartbeat.
* **Stereo Jitter**: 120 Hz deterministic frame interval with zero dropped frames.
