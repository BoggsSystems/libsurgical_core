# High-Speed Data Schemas (FlatBuffers & Zero-Copy Protocol)

This directory defines the zero-copy binary serialization schemas used across all real-time processes, GPU device memory rings, and FPGA PCIe DMA endpoints.

---

## 📜 Schema Files

| Schema File | Namespace | Core Structures & Function |
|---|---|---|
| [`common_types.fbs`](file:///Users/jeffboggs/libsurgical_core/protos/common_types.fbs) | `SurgicalCore.Common` | `Vec3f`, `Vec3d`, `Quaternionf`, `BoundingBox3D`, `TimestampNs` |
| [`sensor_stream.fbs`](file:///Users/jeffboggs/libsurgical_core/protos/sensor_stream.fbs) | `SurgicalCore.Sensors` | `RawInterferometryFrame`, `StereoTrackingFrame`, `PlumeSpectrometryPacket` |
| [`margin_coordinates.fbs`](file:///Users/jeffboggs/libsurgical_core/protos/margin_coordinates.fbs) | `SurgicalCore.Pathology` | `MarginVolumeIsoSurface`, `MarginVertex`, `GalvoTrajectoryPlan`, `LaserPulseTarget` |
| [`safety_events.fbs`](file:///Users/jeffboggs/libsurgical_core/protos/safety_events.fbs) | `SurgicalCore.Safety` | `MotionWatchdogHeartbeat`, `SurgicalAuditRecord`, `ShutterState`, `SafetyInterlockSource` |

---

## 🛠️ Code Generation

To compile the `.fbs` schemas into C++23 / Rust headers using `flatc`:

```bash
# C++23 Header Generation
flatc --cpp --scoped-enums --gen-mutable --gen-object-api -I protos/ -o protos/generated/ protos/*.fbs

# Rust Module Generation
flatc --rust -I protos/ -o protos/generated/rust/ protos/*.fbs

# Python Bindings Generation
flatc --python -I protos/ -o protos/generated/python/ protos/*.fbs
```

---

## ⚡ Memory Alignment & Zero-Copy Ingestion Contract
* **Struct Alignment**: 64-bit boundary alignment matching PCIe Gen 5 DMA packet sizes and AVX-512 SIMD vector registers.
* **GPU Direct Compatibility**: Payloads in `RawInterferometryFrame` map directly into pinned CUDA device pointers (`cudaHostRegister` / GPUDirect RDMA) with **0 byte copy overhead**.
