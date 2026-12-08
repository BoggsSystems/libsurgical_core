# IEC 62304:2006+AMD1:2015 Class C Software Architecture & Software Design Specification (SDS)

**Document ID:** `SC-REG-62304-SDS-001`  
**Platform:** SurgicalCore OS™ v1.0 (`libsurgical_core`) / `SC-200 Orin™` Appliance  
**Software Safety Classification:** **IEC 62304 Class C** (Death or serious injury is possible if autonomous or image-guided energy delivery breaches critical anatomical boundaries)  
**Manufacturer:** Boggs Systems

---

## 1. System Context & Hardware-Software Safety Segregation

SurgicalCore OS™ v1.0 implements a **hardware-segregated Asymmetric Dual-Zone Architecture** per IEC 62304 §5.3.5 to ensure that no defect, kernel panic, memory stall, or SOUP failure in the high-throughput compute processor can cause uncommanded or out-of-envelope therapeutic energy delivery:

```
+-----------------------------------------------------------------------------------+
| ZONE-A: Compute, AI Segmentation & Operator Plane (NVIDIA Jetson Orin NX 16GB)    |
|  - Linux PREEMPT_RT / SCHED_FIFO Real-Time Control Loop (`RealtimeThreadGuard`)   |
|  - 8-Slot Lock-Free Sensor Multiplexer (`SensorMultiplexerRing`, 50 ms TTL)       |
|  - Cryptographic Zero-TOCTOU 3D ONNX Runtime / TensorRT (`OnnxContainerGuard`)    |
|  - 3D Signed-Distance Clearance (`MarginClearanceCalculator`) & SE(3) Kinematics  |
|  - 64-Byte Zero-PHI Flight Recorder & Hash-Chained NVMe WAL (`BlackBox524B`)      |
|  - ABI-Stable C99/C11 & Python 3 OEM Partner SDK (`libsurgical_core_c`)           |
+-----------------------------------------+-----------------------------------------+
                                          | PCIe Gen2 x4 (4 KiB BAR0 MMIO + MSI)
                                          | 0x10EE:0x7024 (Subvendor 0xB066:0x0200)
                                          v
+-----------------------------------------------------------------------------------+
| ZONE-B: Deterministic Hardware Safety Plane (Xilinx Artix-7 XC7A100T-2FGG484I)    |
|  - Trenz TE0712-02-72I33-A SOM on SC200-PCB-MEZZ-REV2 (`sc_artix7_pcie_top.sv`)   |
|  - `sc_safety_saf01.sv`: Combinational (<10 ns @ 100 MHz, <=2 clk) Stage-1 Gate   |
|  - Stage-2 24V Mechanical Shutter Drop Monitor (<=6.0 ms transit optosensor check)|
|  - 64-Bit Even-Parity Actuator FIFO (`sc_galvo_fifo.sv`) & 20 kHz Pacer           |
|  - 6-PHY Demux: XY2-100, HIFU SPI, Robot CAN-FD, Piezo DAC, IRE HV, Fluidics PWM  |
+-----------------------------------------------------------------------------------+
```

### Segregation Guarantees
1. **Independent Clock & Watchdog Domain:** Zone-B (`XC7A100T` @ `100 MHz` core / `125 MHz` PCIe AXI4-Stream) maintains an autonomous hardware down-counter (`wd_counter` in `sc_safety_saf01.sv`). If Zone-A stalls for `> watchdog_timeout_ms` (`5–10 ms`), Zone-B blanks `laser_gate_allow_o` in `1` clock cycle (`10 ns`) and drops `shutter_24v_en_o` without software intervention.
2. **Hardware Comparator Authority:** Zone-B independently compares `REG_MIN_SDF_UM (0x0078)` against `REG_SAFETY_FLOOR_UM (0x007C)`, `REG_MOTION_DISPLACEMENT_UM (0x002C)` against `REG_MOTION_LIMIT_UM (0x003C)`, 64-bit wire-frame even parity (`bit 63`), FIFO underrun, E-Stop loop continuity, foot-pedal state, and cardiac R-wave synchronization.

---

## 2. Software Item & Unit Decomposition (IEC 62304 §5.4 / §5.5)

| Software Item ID | CMake Target / Directory | Safety Class | Primary Responsibilities & Code Units |
| :--- | :--- | :---: | :--- |
| **SWI-01: Multi-Modal HAL** | `surgical_hal` (`src/hal/`) | **Class C** | `ISensorDriver`, `Udp10GbeSensorDriver` (`"SC10"` 72-byte datagram reassembler), `ShmOrV4l2GmslCameraDriver` (`"SCGMSL02"` POSIX SHM / V4L2), `UdpTrackerForceBioDriver` (`"SCTB"` 128-byte 6-DoF/wrench/ECG), `SensorMultiplexerRing`, `ActuatorFramePacker`, `LinuxFPGABus`, `VerilatorFPGABus`, `surgical_fpga.c` PCIe kernel driver. |
| **SWI-02: Signal & Volume Engine** | `surgical_reconstruction` (`src/engine/oct_reconstruction/`) | **Class B** | `KSpaceResampler`, `DispersionCompensator`, `FastFourierTransform`, `EnvelopeDetector`, `SvoVolume` 3D volumetric container. |
| **SWI-03: AI & Cryptographic Guard** | `surgical_ai` (`src/ai/`) | **Class C** | `OnnxContainerGuard` (bright-line synthetic silicon lockout, zero-TOCTOU in-memory `verified_model_bytes`, OpenSSL SHA-256 + ECDSA P-256 + X.509 Root-CA `X509_verify`), `ONNXInferenceEngine`, `TensorRTInferenceEngine`, `MarginClearanceCalculator` (3D Euclidean `d_SDF`), `MarchingCubes`. |
| **SWI-04: Spatial Registration** | `surgical_registration` (`src/engine/registration/`) | **Class C** | `HandEyeCalibrator` (`AX = XB` rigid solver), `SpatialRegistrationEngine` (`T_sensor_to_world` -> `T_world_to_actuator` `SE(3)` chain + registration residual monitor), `BiomechanicalDeformationSolver`. |
| **SWI-05: Trajectory & Energy Control** | `surgical_ablation` (`src/engine/ablation/`) | **Class C** | `FThetaCompensator`, `GalvoTrajectoryPlanner` (target/exclusion masks, thermal interleaving), `ClosedLoopController`. |
| **SWI-06: Class C Safety & 524B WAL** | `surgical_safety` (`src/safety/`) | **Class C** | `IEC62304StateMachine`, `MotionWatchdog`, `RealtimeThreadGuard` (`mlockall`, `SCHED_FIFO`, `clock_nanosleep(TIMER_ABSTIME)`), `BlackBox524BRecorder` (64-byte `"ZPHI"` ring + `"W524"` CRC-32/SHA-256/ECDSA NVMe WAL). |
| **SWI-07: OEM C99 & Python SDK** | `surgical_core_c_shared`, `surgical_core_c_static` (`src/c_api/`, `python/`) | **Class C** | `surgical_core_c.h` / `surgical_core_c.cpp` (`extern "C"` exception firewall, JSON nesting/size preflight, `SE(3)` `SO(3)` orthonormality validator), `python/surgical_core/__init__.py` (`ctypes` OEM bindings). |
| **SWI-08: Clinical Spooler & Portal** | `surgical_clinical`, `surgical_admin_portal`, `surgical_cockpit` | **Class A/B** | Non-real-time DICOM/FHIR outbox spooler (Rust), RBAC audit logs, Qt 6 operator cockpit UI (segregated from hot loop). |
| **HW-RTL-01: Zone-B Safety FPGA** | `hardware/rtl/*.sv` | **Class C (HDL)** | `sc_pkg.sv`, `sc_safety_saf01.sv`, `sc_pacer_20khz.sv`, `sc_galvo_fifo.sv`, `sc_actuator_demux.sv`, `sc_xy2_100_phy.sv`, `sc_hifu_spi_phy.sv`, `sc_robot_canfd_phy.sv`, `sc_ire_hv_phy.sv`, `sc_pcie_axi_bridge.sv`, `sc_artix7_pcie_top.sv`. |

---

## 3. SOUP Inventory & Segregation Controls (IEC 62304 §5.3.3 / §7.1.2)

Machine-readable hashes and PURLs are maintained in [`surgical_core_sbom_cyclonedx.json`](surgical_core_sbom_cyclonedx.json) via `scripts/generate_sbom_524b.py`.

| SOUP Component | Version / Lineage | Safety Role | Risk Control & Segregation Boundary |
| :--- | :--- | :--- | :--- |
| **OpenSSL (`libcrypto` / `libssl`)** | `3.x` (EVP / X.509 / TLS 1.3) | Pre-arming & forensic signing | Invoked strictly during pre-arming (`OnnxContainerGuard`), WAL checkpoint signing (`freeze_fault_window`), and `:8443` mTLS control sessions; never allocates or blocks inside the 20 kHz BAR0 pacer. |
| **ONNX Runtime (`libonnxruntime`)** | `1.17+` C++ API (`Ort::Session`) | 3D volume segmentation | Loaded strictly from immutable RAM buffer (`initialize_from_verified_buffer`) after SHA-256 + ECDSA P-256 Root-CA verification. Output masks are bounded by `MarginClearanceCalculator` and hardware `REG_SAFETY_FLOOR_UM`. |
| **NVIDIA TensorRT / CUDA (Orin NX)** | JetPack 6.x (`nvinfer1`) | Accelerated 3D inference | Optional GPU execution provider on `SC-200 Orin™`; subject to identical `REG_WATCHDOG_HEARTBEAT` and `REG_SAFETY_FLOOR_UM` hardware gates in `SAF-01`. |
| **Qt 6 (`Core/Gui/Quick/Qml`)** | `6.5+` | Operator visualization | Excluded completely from `libsurgical_core_c.{dylib,so}` and headless real-time threads; communicates only via lock-free snapshots. |
| **FlatBuffers** | `23.x+` | Zero-copy IPC schemas | Fixed-offset binary serialization (`protos/*.fbs`) avoiding dynamic heap parsing on sensor/margin streams. |
| **Rust `std` (`surgical_clinical`)** | Rust 2021 Edition | Asynchronous DICOM/FHIR outbox | Runs on isolated background worker pools with circuit-breaker isolation; zero coupling to `SAF-01` or actuation threads. |

---

## 4. Worst-Case Execution Time (WCET) & Real-Time Concurrency Rules

All Class C closed-loop threads operate under strict deterministic execution invariants enforced by `SurgicalCore::Safety::RealtimeThreadGuard` (`src/safety/include/realtime_thread_guard.hpp`):

1. **Memory Page Locking & Pre-Allocation:**
   - `RealtimeThreadGuard::activate()` executes `mlockall(MCL_CURRENT | MCL_FUTURE)` prior to arming so zero virtual-memory page faults occur during energy delivery.
   - All hot-path rings are pre-allocated at construction with cache-line alignment (`alignas(64)`):
     - `Udp10GbeSensorDriver`: `8` static volume slabs (`kSlabPoolSize = 8`), `4` reassembly contexts, `4096`-bit static fragment bitmap.
     - `SensorMultiplexerRing`: `8` slots x `32`-entry `LockFreeRingBuffer` + `8` double/octuple-buffered `FusedMultimodalSnapshot` slots.
     - `BlackBox524BRecorder`: `4,096` x `64`-byte (`256 KiB`) trivially copyable `BlackBox524BFrame` ring protected by per-slot sequence locks (`slot_commit_seq_`).
2. **Real-Time Thread Priority & Drift-Free Pacing:**
   - Control threads acquire `SCHED_FIFO` priority `80` + dedicated CPU core affinity (`CPU_SET` on Orin NX; `THREAD_TIME_CONSTRAINT_POLICY` on macOS HIL hosts).
   - Periodic wakeup uses absolute monotonic deadlines (`clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` / `mach_wait_until`) eliminating cumulative phase drift, while recording `min / mean / p99 / max` wakeup jitter into a 4,096-sample zero-heap ring.
3. **Timing Budget Hierarchy:**
   - **Zone-A Volumetric AI + `SE(3)` Control Tick:** `10–33 ms` (`30–100 Hz` modality-dependent) feeding `REG_WATCHDOG_HEARTBEAT` and `REG_MIN_SDF_UM`.
   - **Zone-B Hardware Pacer (`sc_pacer_20khz.sv`):** `50 us` (`20 kHz` default; `1 kHz` CAN-FD; `100 Hz` HIFU SPI; R-wave gated IRE) popping 64-bit even-parity frames from the 1,024-deep `sc_galvo_fifo.sv`.
   - **Zone-B `SAF-01` Fault-to-Cutoff Latency:** Combinational gate drop `laser_gate_allow_o = 0` in **`<= 1` clock cycle (`10 ns` @ `100 MHz`, latched `fault_clk_delta_o <= 2`)** with **`0` post-fault energy pulses**.
4. **C ABI Exception Firewall (`src/c_api/surgical_core_c.cpp`):**
   - Every `extern "C"` entrypoint traps `std::bad_alloc`, `std::exception`, and `...`, translating faults into explicit `sc_status_t` codes and `thread_local` diagnostics (`sc_last_error_message()`), guaranteeing zero uncaught C++ stack unwinding into C, Rust, or Python callers.
