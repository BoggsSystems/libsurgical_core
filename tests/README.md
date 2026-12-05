# System Test & Verification Suites

This directory contains automated testing suites compliant with **IEC 62304**:

* **`latency_benchmarks/`**: High-precision glass-to-glass timing harnesses validating sensor-to-display latency ($< 8\text{ ms}$) and GPUDirect DMA bandwidth.
* **`safety_interlock_hil/`**: Hardware-in-the-Loop (HIL) test rigs simulating patient sudden movement, verifying that the FPGA drops the laser shutter in $< 2.0\text{ ms}$.
* **`unit/`**: C++ GoogleTest and PyTorch unit tests for algorithmic correctness.
