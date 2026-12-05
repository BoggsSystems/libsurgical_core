# Safety State Machines & Watchdog Modules

**Language**: C++23 / Rust (Memory-Safe Hard Real-Time)

### Submodules:
* **`watchdog/`**: High-frequency motion tracking watchdog monitoring stereoscopic camera streams and triggering FPGA emergency beam cuts if displacement $> 0.1\text{ mm}$ occurs.
* **`state_machine/`**: IEC 62304 Class C surgical state controller enforcing surgeon physical sign-offs before laser firing.
