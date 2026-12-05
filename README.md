# libsurgical_core

**Boggs Systems Universal Closed-Loop Optical Oncology Core SDK**

`libsurgical_core` is the indication-agnostic real-time C++23 / Rust / FPGA-RTL platform extracted from Boggs Systems' closed-loop optical biopsy and cold photo-vaporization architecture. Clinical applications (**SmartMohs™**, **CerviGuard™**, and future oncology indications) link against `libsurgical_core` and supply their own indication profile, AI model, tissue simulator, and UI.

---

## Architecture Overview

1. **Platform Services & Compliance (`clinical`, `types`)**
   - Indication profile & probe/RFID auto-loader, FlatBuffers schemas
   - FDA 21 CFR Part 11 audit logger, crash-safe flight recorder, RBAC
   - Rust `clinical_core` (circuit breaker, DICOM/FHIR spooler & outbox)
2. **Real-Time Pipeline & AI Runtime (`oct`, `registration`, `ai`, `renderer`)**
   - 800 nm OCT reconstruction (k-space resampling, dispersion, FFT, SVO 3D volume)
   - Motorized X-Y mosaic tile stitcher & multi-pass Z-step assembler
   - Stereo/optical registration & tissue biomechanics
   - 3D AI inference runtime (ONNX Runtime / TensorRT + uncertainty)
   - 3D SVO raymarcher & data-driven LUT renderer
3. **Laser Control & Trajectory Engine (`ablation`)**
   - F-theta distortion compensator & 20 kHz XY2-100 galvo frame packer
   - Trajectory planner (target/exclusion masks, thermal interleaving)
   - Femtosecond tissue/ablation simulator
4. **HAL & Parameterized FPGA Safety Plane (`hal`, `safety`, `hardware/rtl`)**
   - FrameGrabber (CXP-12 / RDMA), FPGABus, Stereo/Optical Tracker
   - StageController (X-Y-Z / tunable lens) & ConsumableAuth (RFID/NFC)
   - Parameterized RTL safety state machine (motion limit, safety floor, pre-ablation veto, shutter interlock)

---

## Build

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```
