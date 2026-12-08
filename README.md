# SurgicalCore OS™ v1.0 (`libsurgical_core`)

**Universal Multi-Modal Real-Time Image-Guided & Autonomous Precision Therapy Middleware SDK**  
*IEC 62304 Class C • ISO 14971:2019 • FD&C Act Section 524B Compliant*

`libsurgical_core` is Boggs Systems' modality-agnostic real-time C++23, C99, Python 3, Rust, and SystemVerilog FPGA-RTL execution platform for closed-loop surgical robotics and precision energy delivery on the **`SC-200 Orin™`** medical appliance (**NVIDIA Jetson Orin NX** Zone-A compute + **Xilinx Artix-7 `XC7A100T`** Zone-B hardware safety plane).

---

## 1. Multi-Modal Architecture & Supported Clinical Profiles

SurgicalCore OS™ decouples modality-specific imaging sensors and therapeutic actuators behind an **8-slot lock-free sensor multiplexer** (`SensorMultiplexerRing`), a **zero-TOCTOU 3D ONNX / TensorRT segmentation & `d_SDF` margin engine**, a **rigid `SE(3)` hand-eye spatial registration chain**, and a **64-bit even-parity 6-PHY BAR0 FPGA actuator plane** protected by the **`SAF-01`** `< 10 ns` hardware interlock:

| Canonical Profile ID | Primary 3D Imaging & Tracking Slots | Actuation PHY (`sc_pkg::actuator_frame_t`) | Pacer Rate | Safety Gates (`SAF-01`) |
| :--- | :--- | :--- | :---: | :--- |
| `oct_laser_microablation` | 800 nm 10GbE Spectral OCT (`64^3`) + 120 Hz Stereo RGB-D Pose | `XY2_100` (`PHY 0`) — 16-bit Galvo + `<1 us` AOM + 24V Shutter | `20 kHz` | Motion `<= 75 um`, `d_SDF >= 75 um`, Foot-Pedal, Shutter Optosensor |
| `ultrasound_hifu_ablation` | 3D Phased-Array RF Ultrasound + Optical 6-DoF Tracker | `HIFU_SPI` (`PHY 1`) — Focal Steering & Acoustic Power SPI | `100 Hz` | Motion `<= 120 um`, `d_SDF >= 150 um`, Confidence & Watchdog |
| `fluorescence_robot_resection` | 4K GMSL2 Stereo RGB-D / NIR Fluorescence + 1 kHz 6-Axis Force/Torque | `ROBOT_CANFD` (`PHY 2`) — ISO 11898-1 Velocity Servoing | `1 kHz` | Distal Force Ceiling, `SE(3)` Residual Veto, `d_SDF` Floor |
| `ivus_ecg_pulsed_field` | Rotational IVUS Pullback + 1 kHz Cardiac ECG R-Wave Synchronizer | `IRE_HV` (`PHY 4`) — Biphasic High-Voltage Pulsed-Field Ablation | `20 kHz` | Mandatory Cardiac R-Wave Window (`CAUSE_ECG_WINDOW_VETO`), `d_SDF` Floor |

---

## 2. Build, Verification & SDK Installation

### Build & Run Full CTest Suite
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j8
ctest --test-dir build --output-on-failure
```

### Hardened Production Silicon Release & Sanitizer Builds
```bash
# Production Class C build (strips all SURGICAL_CORE_TEST_HOOKS at compile time)
cmake -S . -B build_prod -DSURGICAL_CORE_PRODUCTION_RELEASE=ON -DBUILD_TESTING=OFF
cmake --build build_prod -j8

# AddressSanitizer + UndefinedBehaviorSanitizer verification build
cmake -S . -B build_asan -DSURGICAL_CORE_ENABLE_SANITIZERS=ON
cmake --build build_asan -j8 && ctest --test-dir build_asan --output-on-failure
```

### Install Public C/C++ OEM SDK (`find_package(SurgicalCore)`)
```bash
cmake --install build --prefix /opt/surgical_core
```
External OEM C/C++ applications link cleanly against `SurgicalCore::c_sdk` or `SurgicalCore::headers`:
```cmake
find_package(SurgicalCore 1.0 REQUIRED)
target_link_libraries(oem_therapy_controller PRIVATE SurgicalCore::c_sdk)
```

---

## 3. OEM Partner SDK Quickstart (C99 & Python 3)

### Pure C99 / C11 ABI (`include/surgical_core/c_api/surgical_core_c.h`)
```c
#include <surgical_core/c_api/surgical_core_c.h>
#include <stdio.h>

int main(void) {
    sc_appliance_handle_t* app = sc_appliance_create();
    if (!app) return 1;

    if (sc_load_canonical_profile(app, "oct_laser_microablation") != SC_OK ||
        sc_configure_and_arm(app) != SC_OK) {
        fprintf(stderr, "Arming failed: %s\n", sc_last_error_message());
        sc_appliance_destroy(app);
        return 1;
    }

    sc_tick_telemetry_t telem;
    if (sc_step_closed_loop_tick(app, &telem) == SC_OK) {
        printf("Tick OK: loop=%.2f ms, d_SDF=%d um, gate=%u, frame=0x%016llx\n",
               telem.loop_latency_ms, telem.min_sdf_um,
               telem.actuation_gate, (unsigned long long)telem.packed_frame64);
    }

    char cert_json[16384];
    size_t written = 0;
    if (sc_export_524b_certificate_json(app, cert_json, sizeof(cert_json), &written) == SC_OK) {
        printf("Exported %zu-byte Zero-PHI FDA 524B certificate\n", written);
    }

    sc_appliance_destroy(app);
    return 0;
}
```

### Python 3 Zero-Dependency `ctypes` OEM SDK (`python/surgical_core/`)
```python
from surgical_core import SurgicalCoreAppliance

with SurgicalCoreAppliance() as app:
    app.load_canonical_profile("fluorescence_robot_resection")
    app.set_max_registration_error_um(75.0)
    app.configure_and_arm()

    telem = app.step_tick()
    print(f"PHY={telem.primary_phy_id} actuator_mm={telem.target_actuator_mm} sdf_um={telem.min_sdf_um}")

    cert = app.export_524b_certificate_dict()
    print(f"Recorded {cert['certificate_body']['total_frames_recorded']} Zero-PHI 64-byte flight frames")
```
Run the Python OEM test suite directly:
```bash
SURGICAL_CORE_C_LIB=build/src/c_api/libsurgical_core_c.dylib python3 -m unittest discover -s python/tests -v
```

---

## 4. `:8443` mTLS Appliance Control Plane & `SC-200 Orin™` Hardware Bring-Up

### TLS 1.3 Mutual-Authenticated Appliance Provisioning (`:8443`)
The `SC-200 Orin™` appliance daemon exposes a TLS 1.3 mutual-authenticated (`mTLS`) control plane on port `:8443`, accepting Root-CA-signed `WorkstationProfilePacket v2.0` bundles from the **Surgical Admin Workstation**, verifying X.509 technician signatures via `OnnxContainerGuard`, enforcing the bright-line synthetic-model silicon lockout, and streaming live Zero-PHI 524B telemetry and V&V compliance certificates.

### Xilinx Artix-7 (`XC7A100T`) Vivado Bitstream & Linux PCIe BAR0 Driver
1. **Synthesize & Place-and-Route Zone-B FPGA Bitstream (`Trenz TE0712-02-72I33-A`):**
   ```bash
   vivado -mode batch -source hardware/vivado/build_sc200_bitstream.tcl
   ```
   Generates the `pcie_7x_0` Gen2 x4 endpoint (`0x10EE:0x7024`, Subvendor `0xB066:0x0200`, 4 KiB BAR0 MMIO, MSI) and verifies timing closure (`WNS >= 0 ns`, `TNS == 0 ns`) against `hardware/constraints/sc200_te0712_xc7a100t.xdc`.
2. **Build & Load Linux PCIe Kernel Driver (`src/hal/linux_driver/`):**
   ```bash
   make -C src/hal/linux_driver
   sudo insmod src/hal/linux_driver/surgical_fpga.ko
   ```
   Exposes `/dev/surgical_fpga0` (`4 KiB` `mmap` BAR0 window + MSI fault `poll()` wakeup) consumed by `SurgicalCore::HAL::LinuxFPGABus`.

---

## 5. Regulatory & Cybersecurity Engineering Dossiers

- [`docs/regulatory/IEC_62304_CLASS_C_SOFTWARE_ARCHITECTURE_AND_SDS.md`](docs/regulatory/IEC_62304_CLASS_C_SOFTWARE_ARCHITECTURE_AND_SDS.md) — Class C Zone-A/Zone-B segregation, unit decomposition, SOUP controls, and WCET / `RealtimeThreadGuard` concurrency rules.
- [`docs/regulatory/ISO_14971_MULTIMODAL_HAZARD_TRACEABILITY_MATRIX.md`](docs/regulatory/ISO_14971_MULTIMODAL_HAZARD_TRACEABILITY_MATRIX.md) — Complete traceability across all 11 `SAF-01` hardware fault causes, sensor TTL, `SE(3)` registration veto, and `.onnx` Root-CA enforcement.
- [`docs/regulatory/FDA_524B_CYBERSECURITY_THREAT_MODEL_AND_PKI.md`](docs/regulatory/FDA_524B_CYBERSECURITY_THREAT_MODEL_AND_PKI.md) — STRIDE threat model, `:8443` TLS 1.3 mTLS PKI, zero-TOCTOU `Ort::Session` RAM loading, AES-256-GCM hardware-KEK key sealing, `"ZPHI"`/`"W524"` WAL, and CycloneDX SBOM lifecycle.
- [`docs/regulatory/surgical_core_sbom_cyclonedx.json`](docs/regulatory/surgical_core_sbom_cyclonedx.json) — Machine-readable CycloneDX 1.5 SBOM generated by `scripts/generate_sbom_524b.py`.
