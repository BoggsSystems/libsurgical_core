# SC-200 REV 2.2 Iron-Bird Physical Bring-Up Checklist

**Target Hardware:** NVIDIA Jetson Orin NX (`aarch64`, SM87) + Trenz Electronic `TE0712-02-72I33-A` (Xilinx Artix-7 `XC7A100T-2FGG484I`) on Carrier `SC200-PCB-MEZZ-REV2`  
**Contract Baseline:** `v1.2.0` (`main` @ `105be85`) — PCIe Gen2 (`5.0 GT/s`, x1/x2/x4 default x4, `100 MHz HCSL REFCLK`), zero `LAN9252`, BAR0 `DNA_PORT` at `0x08C`/`0x090`, Stage-8A `FAT-27` (`27/27`, `<2000.0 ns`, `efuse_untouched_verified: true`)

> [!IMPORTANT]
> Every step marked **`IRON-BIRD-VERIFY`** below cannot be proven on the macOS hostless simulation environment and **MUST** be executed and signed off on Day 1 when physical Orin NX + `TE0712-02` silicon arrives. Zero simulated proofs may substitute for these physical measurements.

---

## 0. Pre-Bring-Up Prerequisites & Known Gaps

- [x] **IB-001 (`CLEARED` — Pre-Hardware Vivado Build) — Stage-8A PCIe Top Wrapper for `sc_fpga_diag_fat.sv`:**  
  Wrapped `sc_fpga_diag_fat.sv` in [`sc_artix7_diag_pcie_top.sv`](file:///Users/jeffboggs/libsurgical_core/hardware/rtl/sc_artix7_diag_pcie_top.sv) (`pcie_7x_0` Gen2 + `sc_pcie_axi_bridge`, zero clinical DSP/trajectory/SDF RTL) with [`sc200_diag_te0712_xc7a100t.xdc`](file:///Users/jeffboggs/libsurgical_core/hardware/constraints/sc200_diag_te0712_xc7a100t.xdc) and [`build_sc200_diag_bitstream.tcl`](file:///Users/jeffboggs/libsurgical_core/hardware/vivado/build_sc200_diag_bitstream.tcl). Built in Vivado `2026.2` (`sc200_fat_diag.bit` + `.mcs`, `WNS = +5.882 ns`, `WHS = +0.130 ns`, `0` DRC errors, `0` failing endpoints; `sc200_fat_diag.bit` SHA-256: `7a1adf67dcfc0c7950c77bd16e3963e030e757c951f7d0f1c95279aba4bd45d2`).
- [ ] **IB-002 (`IRON-BIRD-VERIFY`) — Carrier Pinout & Clock Audit:**  
  Verify GTP Quad 216 transceiver pins (`pcie_rx_p/n[0..3]`, `pcie_tx_p/n[0..3]`), `pcie_refclk_100m_p/n` (`F6`/`E6`), `pcie_perst_n` (`AB7`), and `sys_clk_100m_p/n` (`J19`/`H19`) in [`sc200_te0712_xc7a100t.xdc`](file:///Users/jeffboggs/libsurgical_core/hardware/constraints/sc200_te0712_xc7a100t.xdc) against the physical `TE0712-02` B2B + `SC200-PCB-MEZZ-REV2` schematic. Confirm `100.000 MHz HCSL` clock amplitude/termination on the carrier clock buffer via oscilloscope.

---

## 1. Artix-7 (`XC7A100T-2FGG484I`) Vivado P&R, PCIe Gen2 & `DNA_PORT`

- [x] **IB-010 (`CLEARED` — Pre-Hardware Vivado Build) — Vivado Batch Bitstream & Timing Closure:**  
  Clinical bitstream built non-interactively in Vivado `2026.2` via [`build_sc200_bitstream.tcl`](file:///Users/jeffboggs/libsurgical_core/hardware/vivado/build_sc200_bitstream.tcl) (`pcie_7x_0_sim_stub.sv` excluded, real `pcie_7x_0` IP instantiated): `sc200_te0712_xc7a100t.bit` + `.mcs`, `WNS = +5.770 ns`, `WHS = +0.159 ns`, `WPWS = +4.146 ns`, `0` failing endpoints out of `477`, `0` DRC errors.
  ```bash
  SC200_PCIE_LINK_WIDTH=4 vivado -mode batch -source hardware/vivado/build_sc200_bitstream.tcl
  ```
  - **Pass Criteria:**
    - `CONFIG.Link_Speed == "5.0_GT/s"` (Gen2 ONLY; never `8.0_GT/s`), `CONFIG.Ref_Clk_Freq == 100_MHz`, `CONFIG.Bar0_Size == 4` (4 KiB), `CONFIG.MSI_Enabled == true`.
    - Worst Negative Slack (WNS) `>= 0.000 ns` and Worst Hold Slack (WHS) `>= 0.000 ns` at `sys_clk_100m` (`100 MHz`) and `user_clk_out` (`250 MHz` for x4 Gen2 64-bit per PG054; `125 MHz` for x1/x2) including the 4.0 ns Gray-coded CDC `set_max_delay -datapath_only` constraints.
- [ ] **IB-011 (`IRON-BIRD-VERIFY`) — `lspci` PCIe Gen2 (`5.0 GT/s`) Enumeration, BAR0, DMA & MSI:**  
  On the Jetson Orin NX root port after JTAG/QSPI programming:
  ```bash
  sudo lspci -vv -d 10ee:7024
  ```
  - **Pass Criteria:**
    - `Vendor: 10ee`, `Device: 7024`, `Subsystem: b066:0200`.
    - `LnkCap: Speed 5GT/s, Width x4` (or configured `x1`/`x2`) and `LnkSta: Speed 5GT/s, Width x4` (no Gen1 `2.5GT/s` downgrade).
    - `Region 0: Memory at ... (32-bit, non-prefetchable) [size=4K]` and MSI `Enable+` active.
- [ ] **IB-012 (`IRON-BIRD-VERIFY`) — `surgical_fpga.ko` Kernel Module Build & Degraded-Link Gate:**  
  Compile [`src/hal/linux_driver/surgical_fpga.c`](file:///Users/jeffboggs/libsurgical_core/src/hal/linux_driver/surgical_fpga.c) against the target JetPack 6 `PREEMPT_RT` kernel headers:
  ```bash
  make -C src/hal/linux_driver KDIR=/lib/modules/$(uname -r)/build
  sudo insmod src/hal/linux_driver/surgical_fpga.ko
  dmesg | grep surgical_fpga
  ```
  - **Pass Criteria:**
    - Clean compile with zero warnings; `dmesg` reports `5.0 GT/s x4` with no `DEGRADED` warning.
    - Negative bench test: force a Gen1 (`2.5 GT/s`) or narrow link and confirm `surgical_fpga` logs `dev_warn` and **fails probe with `-ENODEV`** unless `allow_degraded_link=1` is explicitly passed.
    - Execute `test_linux_fpga_driver` on target and confirm **7/7 tests pass** (including BAR0 read/write, DMA ring transfer, MSI wakeup, `SURGICAL_IOC_GET_LINK_INFO`, and `SURGICAL_IOC_GET_SILICON_DNA`).
- [ ] **IB-013 (`IRON-BIRD-VERIFY`) — Real 57-Bit Xilinx `DNA_PORT` Readout Match:**  
  Compare BAR0 `0x08C` (`REG_SILICON_DNA_LO`) / `0x090` (`REG_SILICON_DNA_HI`) against Vivado Hardware Manager (`REGISTER.EFUSE.FUSE_DNA`):
  ```bash
  cat /sys/class/surgical_fpga/surgical_fpga0/silicon_dna
  ```
  - **Pass Criteria:** Bit `[31]` (`dna_valid`) is `1`, bits `[30:25]` are `0`, and the 57-bit value matches Vivado HW Manager (no longer simulation constant `0x1A2B3C4D5E6F789`).

---

## 2. Jetson Orin NX `PREEMPT_RT` OS, 24h `cyclictest` & A/B OTA / LUKS2

- [ ] **IB-020 (`IRON-BIRD-VERIFY`) — Target `JetPack 6` / `Ubuntu 22.04 PREEMPT_RT` Image Build & Boot:**  
  On a Linux build host with NVIDIA L4T BSP (`r36.4.0`+) and root privileges, run [`build_orin_preempt_rt_image.sh`](file:///Users/jeffboggs/libsurgical_core/infra/orin_os_image/build_orin_preempt_rt_image.sh) and flash NVMe.
  - **Pass Criteria:**
    - `uname -a` confirms `PREEMPT_RT`.
    - `cat /proc/cmdline` contains `isolcpus=2-5 nohz_full=2-5 rcu_nocbs=2-5 irqaffinity=0-1 pcie_aspm=off`.
    - `systemctl status surgical_appliance_daemon.service` is `active (running)` with `CPUAffinity=2-5`, `CPUSchedulingPolicy=fifo`, `LimitMEMLOCK=infinity`, and `/dev/surgical_fpga0` ACL active.
- [ ] **IB-021 (`IRON-BIRD-VERIFY`) — 24-Hour `cyclictest` Jitter Histogram on `isolcpus=2-5`:**  
  Run a continuous 24-hour latency benchmark on isolated Zone-A cores `2-5` under concurrent PCIe DMA, GPU raymarch, and EtherCAT load:
  ```bash
  sudo cyclictest --mlockall --smp --priority=95 --interval=200 --affinity=2-5 --duration=24h --histofall=200 > cyclictest_24h.txt
  ```
  - **Pass Criteria:** Zero missed watchdog windows (`<10 ms` FPGA heartbeat), max wakeup latency well below deterministic 20 kHz / 1 kHz control jitter envelope (record exact min/avg/p99/max histogram in device history record).
- [ ] **IB-022 (`IRON-BIRD-VERIFY`) — `LUKS2` Encryption & OP-TEE `/dev/teepriv0` Unlock:**  
  Run [`luks2_provision_and_unlock.sh`](file:///Users/jeffboggs/libsurgical_core/infra/orin_os_image/luks2_provision_and_unlock.sh) (`--provision` then `--unlock`) on `/dev/nvme0n1p3` (`sc200_data`) with OP-TEE `tee-supplicant.service` running.
  - **Pass Criteria:** `/dev/teepriv0` unseals `sc200-luks2-kek` via `/usr/lib/aarch64-linux-gnu/libckteec.so.0` and mounts `/var/lib/surgical_core` without any plaintext passphrase on disk.
- [ ] **IB-023 (`IRON-BIRD-VERIFY`) — `nvbootctrl` / `RAUC` A/B Atomic OTA Rollback Gate:**  
  Run [`sc200_ab_ota_health_gate.sh`](file:///Users/jeffboggs/libsurgical_core/infra/orin_os_image/sc200_ab_ota_health_gate.sh) after an A/B slot update, and verify negative fault injection (e.g., stopped daemon or missing FPGA endpoint) triggers `rauc status mark-bad booted` and `nvbootctrl set-active-boot-slot <fallback>`.

---

## 3. Stage-8A Cleanroom Diagnostic Image & Live `FAT-27` with SCPI Oscilloscope

- [ ] **IB-030 (`IRON-BIRD-VERIFY`) — Cleanroom `sc200-fat-diag.img` Packaging:**  
  Package the read-only CM diagnostic image on Linux via [`build_stage8a_fat_diag_img.sh`](file:///Users/jeffboggs/libsurgical_core/infra/orin_os_image/build_stage8a_fat_diag_img.sh) and run `--verify-rootfs`.
  - **Pass Criteria:** Exit code `0`; zero `.onnx`, `.engine`, `.trt`, Ottawa PKI keys, private key PEMs, or proprietary clinical DSP/ablation/AI binaries present.
- [ ] **IB-031 (`IRON-BIRD-VERIFY`) — Live `sc200-fat-runner` (`27/27`) & Physical SCPI `<2.0 µs` `SAF-01` Scope Trace:**  
  Connect bench oscilloscope via LAN/SCPI (`--scpi-host <SCOPE_IP> --scpi-port 5025`) with Channel 1 on the `SAF-01` hardware fault input pin and Channel 2 on the actuation gate / laser enable output (`actuation_en_o` / `shutter_24v_en_o`). Execute **without `--simulate`**:
  ```bash
  ./scripts/fat_runner/sc200-fat-runner \
      --unit-sn SC200-REV22-0001 \
      --cm-facility OTTAWA-CM-01 \
      --inspector <QA_ID> \
      --scpi-host <SCOPE_IP> --scpi-port 5025 \
      --out /var/tmp/sc200_fat_attestation.json
  ```
  - **Pass Criteria:**
    - `execution_mode == "LIVE_HARDWARE"` (`FAT_01`..`FAT_08` `27/27` checks passed).
    - `pcie_link_speed_gts == 5.0`, `pcie_refclk_mhz == 100.0`, `pcie_refclk_type == "HCSL"`, `efuse_untouched_verified == true`.
    - Physical oscilloscope `:MEASure:DELay?` `fault_to_gate_shutoff_ns <= 2000.0` (`<2.0 µs`), `REG_FAULT_CLK_DELTA <= 2`, waveform CSV & PNG screenshot SHA-256 captured.
    - `FAT_04` 6/6 physical PHY electrical loopbacks pass; `FAT_06` 24V E-Stop & mechanical shutter W1C latches stay sticky while faulted and persist until explicit W1C after re-closure.

---

## 4. Physical EtherCAT `CiA 402` + `DC SYNC0` & Robot Virtual Fixtures

- [ ] **IB-040 (`IRON-BIRD-VERIFY`) — Raw `AF_PACKET` (`0x88A4`) Layer-2 Bring-Up:**  
  Grant `CAP_NET_RAW` (or run under hardened service capability) on the Orin NX `100BASE-TX/1000BASE-T` dedicated EtherCAT NIC (confirming zero `LAN9252` dependency) and instantiate `LinuxAfPacketEtherCatTransport` in [`ethercat_master_actuator_driver.hpp`](file:///Users/jeffboggs/libsurgical_core/include/surgical_core/robotics/ethercat_master_actuator_driver.hpp).
  - **Pass Criteria:**
    - Physical 6-axis servo slaves transition cleanly through `CiA 402` `0x0006 -> 0x0007 -> 0x000F` in **CSP (`0x08`)** and **CST (`0x0A`)** modes with zero unexpected `WKC` mismatches.
    - Measure `DC SYNC0` phase drift & cyclic jitter on the physical Ethernet wire (`PiDistributedClockSync`) over >= 1 hour at 1 kHz / 2 kHz cycle rate.
    - Verify physical `RobotVirtualFixtureController` stops inward normal velocity smoothly at $d_{\text{stop}} > d_{\text{SAF-01}}$ and triggers `REG_MIN_SDF_UM` / `SAF-01` hardware trip when `d_SDF` breaches the floor.

---

## 5. Orin SM87 TensorRT `<1.8 ms` WCET, Zero-Copy & Native Linux Vulkan 1.3 Cockpit

- [ ] **IB-050 (`IRON-BIRD-VERIFY`) — Orin SM87 `SC_ENABLE_TENSORRT=ON` Build & `<1.8 ms` WCET:**  
  Build `libsurgical_core` natively on JetPack 6 Orin NX with CUDA + TensorRT (`-DSC_ENABLE_TENSORRT=ON`) and execute `TensorRtBackendZerocopyTestSuite` + real ONNX surgical segmentation engine:
  ```bash
  cmake -B build_orin -DCMAKE_BUILD_TYPE=Release -DSC_ENABLE_TENSORRT=ON
  cmake --build build_orin -j8
  ctest --test-dir build_orin -R TensorRtBackendZerocopyTestSuite --output-on-failure
  ```
  - **Pass Criteria:**
    - `cudaGraph` capture + replay executes in hardware mode (no CPU fallback) with measured WCET `<= 1.8 ms` on Jetson Orin SM87 (`orin_sm87_wcet_verified == true`).
    - Validate `NvBufSurface` DMA-BUF zero-copy handoff from camera/CoaXPress ingress and `AF_XDP` UMEM (`"SC10"`) frame ingress without host staging copies.
- [ ] **IB-051 (`IRON-BIRD-VERIFY`) — Native Linux NVIDIA Vulkan 1.3 Compute & `:8443` Cockpit:**  
  Run `VulkanRenderingTestSuite`, `CockpitSpirvAndMtlsTestSuite`, and interactive `surgical_cockpit_gui` on Orin NX with the NVIDIA Linux Vulkan ICD (`/usr/share/vulkan/icd.d/nvidia_icd.json`):
  - **Pass Criteria:**
    - `VulkanRenderer::get_device_info().backend_mode == ComputeBackendMode::NATIVE_VULKAN_1_3` and `is_hardware_gpu == true`.
    - Live `:8443` mTLS `WorkstationProfilePacket v2.0` push from Biomed Workstation dynamically updates modality palette, UI badges, and 3D `d_SDF` margin shells without restart, including when `--biomed-url` is active.
- [ ] **IB-052 (`IRON-BIRD-VERIFY`) — Hospital PACS/EHR/ATNA TLS 1.3 Mutual-TLS Integration:**  
  Point `surgical_clinical` (`QIDO-RS`, `WADO-RS`, `STOW-RS`, `FHIR R4`, `RFC 5425 IHE ATNA Syslog`) at staging hospital PACS/EHR/Syslog servers using provisioned Ottawa PKI client certs + hospital CA bundle and confirm `TLSv1.3` (`TLS1_3_VERSION`) negotiation and rejection of `TLS 1.2` / untrusted CAs.

---

## 6. OP-TEE `libckteec.so.0` PKCS#11 Swap & Stage-8B Ottawa Provisioning

- [ ] **IB-060 (`IRON-BIRD-VERIFY`) — `BlackBox524BRecorder` + `OP-TEE` PKCS#11 Hardware Token:**  
  Point `Pkcs11HardwareKeyStore` at `/usr/lib/aarch64-linux-gnu/libckteec.so.0` (instead of macOS `libsofthsm2.so`) with an initialized OP-TEE PKCS#11 slot (`C_GetFunctionList`), bind via `BlackBox524BRecorder::set_hardware_keystore(...)`, and verify non-extractable ECDSA P-256 (`CKA_SENSITIVE=TRUE`, `CKA_EXTRACTABLE=FALSE`) ASN.1 DER signatures on persistent NVMe WAL entries and `:8443` mTLS `CertificateVerify`.
- [ ] **IB-061 (`IRON-BIRD-VERIFY`) — Stage-8B Ottawa `odmfuse.sh` PKC/SBK & Artix-7 eFUSE Locking Ceremony:**  
  Using a validated Stage-8A `27/27` JSON attestation (`efuse_untouched_verified == true`), run [`sc200_stage8b_provision.py`](file:///Users/jeffboggs/libsurgical_core/scripts/stage8b_provision/sc200_stage8b_provision.py):
  1. Confirm SQLite ledger uniqueness on `(unit_serial_number, orin_nx_ecid_hex, artix7_dna_port_hex)`.
  2. Inspect the generated `odmfuse_<SN>.sh` (`--noburn` dry-run first!) and `vivado_efuse_<SN>.tcl` (`REGISTER.EFUSE.FUSE_DNA` match).
  3. **IRREVERSIBLE CEREMONY:** Remove `--noburn` on NVIDIA `odmfuse.sh` (burning Orin NX PKC 3K RSA + SBK-256 + `ODM_PRODUCTION_MODE`) and uncomment `program_hw_efuse` in `vivado_efuse_<SN>.tcl` (burning Artix-7 AES-256 `.nky` key + RSA key hash).
  4. Reboot unit and verify fused secure boot + encrypted bitstream load + `:8443` mTLS operational handshake.

---

## 7. Iron-Bird Bring-Up Sign-Off Ledger

| Gate ID | Subsystem | Owner | Measured Value / Evidence | Pass / Fail | Sign-Off & Date |
|---|---|---|---|---|---|
| `IB-001` | Stage-8A Diag Wrapper & Bitstream | Hardware / RTL | `sc200_fat_diag.bit` (`WNS +5.882 ns`, `WHS +0.130 ns`, `0` DRC) | PASS | Pre-Hardware Vivado `2026.2` |
| `IB-002` | Carrier Pins & `100 MHz HCSL` Clock | Hardware / RTL | | | |
| `IB-010` | Clinical Vivado Gen2 Timing & Bitstream | RTL / HAL | `sc200_te0712_xc7a100t.bit` (`WNS +5.770 ns`, `WHS +0.159 ns`) | PASS | Pre-Hardware Vivado `2026.2` |
| `IB-011..013` | `lspci`, `surgical_fpga.ko`, `DNA_PORT` | RTL / HAL | | | |
| `IB-020..023` | `PREEMPT_RT`, 24h `cyclictest`, `LUKS2`/OP-TEE, A/B OTA | OS / Security | | | |
| `IB-030..031` | Cleanroom `sc200-fat-diag.img` & Live `FAT-27` SCPI `<2.0 µs` | Mfg / QA | | | |
| `IB-040` | Raw `AF_PACKET` `CiA 402` + `DC SYNC0` + SDF Virtual Fixtures | Robotics | | | |
| `IB-050..052` | Orin SM87 TRT `<1.8 ms`, Linux Vulkan 1.3, Hospital TLS 1.3 | AI / GPU / IO | | | |
| `IB-060..061` | OP-TEE `libckteec.so.0` & Ottawa Stage-8B Fuse Ceremony | Security / Ops | | | |
