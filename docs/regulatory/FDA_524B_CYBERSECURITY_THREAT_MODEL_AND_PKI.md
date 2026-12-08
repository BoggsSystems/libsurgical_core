# FDA Section 524B Cybersecurity Threat Model, Cryptographic PKI & SBOM Dossier

**Document ID:** `SC-REG-524B-SEC-001`  
**Regulatory Basis:** FD&C Act Section 524B (*Ensuring Cybersecurity of Medical Devices*), FDA Premarket Cybersecurity Guidance (2023/2025), AAMI TIR57  
**Platform:** SurgicalCore OS™ v1.0 (`libsurgical_core`) / `SC-200 Orin™` Appliance

---

## 1. Security Architecture & Trust Boundaries

SurgicalCore OS™ enforces four cryptographic trust boundaries across provisioning, AI model execution, physical hardware actuation, and post-market forensic logging:

```
+-----------------------------+        TLS 1.3 Mutual-Auth (:8443)         +----------------------------------+
| Surgical Admin Workstation  | <========================================> | SC-200 Orin™ Appliance Daemon    |
|  - Offline Root-CA PKI      |   X.509v3 Client + Server Certs (P-256)    |  - Pinned Root-CA Trust Ring     |
|  - Signs WorkstationProfile |   Signed WorkstationProfilePacket v2.0     |  - JSON Preflight (<=1MB, d<=64) |
+-----------------------------+                                            +----------------+-----------------+
                                                                                            |
                                                   Atomic Single-Read RAM Buffer (Zero-TOCTOU)
                                                   SHA-256 + ECDSA P-256 + X509_verify + Bright-Line Check
                                                                                            v
+-----------------------------+      AES-256-GCM Sealed Identity Key       +----------------------------------+
| Crash-Safe NVMe 524B WAL    | <----------------------------------------- | Closed-Loop Runtime & SAF-01     |
|  - 64B Zero-PHI "ZPHI" Ring |      OP-TEE / TPM 2.0 256-bit Hardware KEK |  - Ort::Session from RAM bytes   |
|  - "W524" CRC32 + SHA256 Hk |      0600 POSIX O_APPEND + Fault fsync()   |  - 64-bit Even-Parity BAR0 FIFO  |
+-----------------------------+                                            +----------------------------------+
```

---

## 2. STRIDE Threat Model & Mitigations

| STRIDE Category | Threat Scenario | Attack Surface | Implemented Technical Mitigation (Code Reference) | Verification Evidence |
| :--- | :--- | :--- | :--- | :--- |
| **Spoofing** | Unauthorized workstation or rogue technician pushes forged procedure profile or unsigned `.onnx` weights. | `:8443` provisioning endpoint / `WorkstationProfilePacket` JSON / `sc_configure_and_arm`. | TLS 1.3 mTLS mutual certificate authentication on `:8443` + `OnnxContainerGuard` pinned Root-CA `X509_verify` (`CA:TRUE` basic constraint check, validity window check) and ECDSA P-256 signature verification over `sha256:customer_signoff_id`. | `test_phase1_crypto_wal_and_se3_rt.cpp`, `test_phase4_c_abi_and_fuzz_parsers.cpp` |
| **Tampering** | TOCTOU file-swap replacing `.onnx` file on disk between SHA-256 check and `Ort::Session` load; or PCIe/WAL bit corruption. | Filesystem `.onnx` path; PCIe BAR0 FIFO; NVMe WAL journal. | **Zero-TOCTOU:** `OnnxContainerGuard::validate_and_load_for_arming` reads `.onnx` once into immutable `std::shared_ptr<const std::vector<uint8_t>>`, hashes RAM bytes, and initializes `ONNXInferenceEngine::initialize_from_verified_buffer` directly from memory. BAR0 enforces 64-bit even parity; WAL enforces IEEE CRC-32 + SHA-256 hash chain `H_k` + ECDSA P-256 signatures. | `test_phase1_crypto_wal_and_se3_rt.cpp`, `tb_sc_pcie_and_canfd.sv` |
| **Repudiation** | Post-incident deletion or alteration of safety fault telemetry to conceal an interlock trip. | `BlackBox524BRecorder` ring buffer & NVMe WAL journal. | `BlackBox524BRecorder::freeze_fault_window` links every fault window to genesis hash `0^64` via `H_k = SHA256(H_{k-1} || window_bytes || hazard_id)` and signs `H_k` with the hardware-KEK-sealed device ECDSA P-256 private key. Any single-bit mutation invalidates `verify_ledger_integrity()` and `recover_and_verify_wal()`. | `test_multimodal_hal_and_524b.cpp`, `test_phase1_crypto_wal_and_se3_rt.cpp`, `test_phase4_c_abi_and_fuzz_parsers.cpp` |
| **Information Disclosure** | Leakage of Protected Health Information (PHI / HIPAA identifiers) or device private keys via diagnostic logs. | Flight recorder frames, exported 524B certificates, on-disk device identity key. | **Architectural Zero-PHI:** `BlackBox524BFrame` is a `static_assert(sizeof == 64)` trivially copyable numeric struct with zero pointers, zero strings, and explicit `"ZPHI"` (`0x5A504849`) guard word. Device ECDSA P-256 private key is sealed at rest using OpenSSL `EVP_aes_256_gcm` (96-bit CSPRNG IV + 128-bit auth tag, `0600` perms) under a 256-bit OP-TEE/TPM hardware KEK (`load_or_seal_identity_key`). | `blackbox_524b_recorder.hpp` (`static_assert`), `test_phase1_crypto_wal_and_se3_rt.cpp` |
| **Denial of Service** | Malformed JSON nesting bomb, oversized 10GbE `"SC10"` UDP fragment header, or host OS stall starving closed-loop control. | `sc_load_workstation_packet_json`, `Udp10GbeSensorDriver`, Zone-A Linux user space. | Linear-time `preflight_validate_json_packet` rejects `> 1 MiB` or depth `> 64`; `Udp10GbeSensorDriver::process_datagram` bounds-checks 64-bit `frag_offset_bytes + frag_payload_bytes <= total_frame_bytes <= slab_size` in pre-allocated 8-slab pool; Zone-B FPGA `SAF-01` hardware watchdog transitions appliance to fail-safe blanked state within `10 ms` if Zone-A stalls. | `test_phase4_c_abi_and_fuzz_parsers.cpp` (`2,900+` adversarial fuzz inputs), `tb_sc_fpga.sv` |
| **Elevation of Privilege** | Synthetic benchmark AI model deployed onto clinical ablation hardware, or compile-time test hooks left in production firmware. | `ai_container.is_synthetic_benchmark_only`; `SURGICAL_CORE_TEST_HOOKS`. | Hard bright-line regulatory veto (`kSyntheticSiliconVetoMsg` / `SC_ERR_BRIGHT_LINE_VETO`) unconditionally blocks synthetic ONNX containers on `PHYSICAL_SILICON` even when Root-CA signed. `-DSURGICAL_CORE_PRODUCTION_RELEASE=ON` strips `SURGICAL_CORE_TEST_HOOKS` at compile time. | `CMakeLists.txt` (line 38–57), `test_phase4_c_abi_and_fuzz_parsers.cpp` |

---

## 3. Cryptographic PKI Hierarchy & Provisioning Lifecycle

1. **Offline Boggs Systems / OEM Medical Root-CA (ECDSA P-256, X.509v3 `basicConstraints = critical,CA:TRUE`):**
   - Air-gapped HSM root authority enrolled into the appliance trust store (`OnnxContainerGuard::enroll_trusted_signer_pubkey_pem` / `sc_enroll_trusted_signer_pem`).
2. **Provisioning Workstation / Clinical Engineer Leaf Certificates (ECDSA P-256, X.509v3 `basicConstraints = critical,CA:FALSE`):**
   - Issued by the Root-CA (`issue_x509_cert_p256_pem`).
   - Authenticates `:8443` TLS 1.3 mutual-TLS provisioning sessions (`TLS_AES_256_GCM_SHA384`) and signs `WorkstationProfilePacket v2.0` manifests (`ECDSA-SHA256` over `<64-hex-onnx-sha256>:<customer_liability_signoff_id>`).
   - Verified on-appliance via OpenSSL `X509_verify`, `X509_check_ca`, issuer/subject DN matching, and `ASN1_TIME` validity enforcement prior to arming.
3. **Hardware-Sealed Appliance Forensic Identity Key (ECDSA P-256 + AES-256-GCM):**
   - Unique per-appliance keypair generated via `EVP_EC_gen("P-256")` and sealed to NVMe (`0600` mode + `fsync`) via `BlackBox524BRecorder::load_or_seal_identity_key` using AES-256-GCM authenticated encryption keyed by the Orin NX OP-TEE / TPM 2.0 hardware KEK (`"SCKE"` envelope).
   - Public key PEM is written as the genesis record (`WAL_REC_IDENTITY_PUBKEY`) of every `"W524"` WAL journal and embedded into exported 524B V&V compliance certificates for independent third-party audit verification.

---

## 4. Crash-Safe Zero-PHI `"W524"` / `"ZPHI"` Write-Ahead Log (WAL) Format

- **In-Memory Hot Path:** 4,096-slot cache-line-aligned circular buffer of 64-byte `BlackBox524BFrame` records (`monotonic_ns`, `rtl_clk_tick`, `bar0_status_flags`, `bar0_interlock_cause`, `min_sdf_um`, `motion_disp_um`, `ch_a`, `ch_b`, `ch_c`, `phy_id`, `gate_state`, `fifo_depth`, `fault_clk_delta`, `loop_latency_us`, `frame_seq_lo`, `zero_phi_guard = 0x5A504849 ("ZPHI")`, and IEEE 802.3 `crc32` over bytes `[0..59]`).
- **On-Disk Append-Only Journal:** Opened with `O_CREAT | O_RDWR | O_APPEND` (`0600`). Every record is prefixed with a 16-byte `"W524"` (`0x34323557`) header carrying `record_type`, `payload_bytes` (`<= 64 MiB` cap), and `payload_crc32`. Any `SAF-01` fault frame or frozen checkpoint triggers immediate POSIX `fsync()` durability.
- **Forensic Recovery:** `BlackBox524BRecorder::recover_and_verify_wal()` validates every `"W524"` header, payload CRC-32, frame `"ZPHI"` magic, frame CRC-32, sequential SHA-256 chain link `H_k`, and OpenSSL ECDSA P-256 signature—failing closed on any truncation, bit-flip, or key mismatch.

---

## 5. Software Bill of Materials (SBOM) & Vulnerability Management (524B(b)(3))

- **Automated CycloneDX 1.5 Generation:** `python3 scripts/generate_sbom_524b.py` introspects the active CMake cache, internal C++23/Rust/SystemVerilog module SHA-256 digests, and linked SOUP dependencies (OpenSSL, ONNX Runtime, TensorRT, Qt 6, FlatBuffers, Cargo crates) to emit [`surgical_core_sbom_cyclonedx.json`](surgical_core_sbom_cyclonedx.json).
- **Continuous Vulnerability & Fuzz Gating:** Every release build executes the 20-scenario multi-modal ISO 14971 hardware hazard matrix (`test_multimodal_e2e_profiles`), cryptographic TOCTOU/WAL/RT verification (`test_phase1_crypto_wal_and_se3_rt`), cycle-accurate RTL co-simulation (`test_phase1_3_rtl_and_physical_hal`), and the `2,900+`-input deterministic adversarial parser fuzz corpus (`test_phase4_c_abi_and_fuzz_parsers`) under optional `-DSURGICAL_CORE_ENABLE_SANITIZERS=ON` (`ASan + UBSan`).
