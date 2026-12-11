#pragma once

/**
 * @file surgical_core.hpp
 * @brief SurgicalCore OS™ v1.0 Public Multi-Modal SDK Master Umbrella Header.
 *
 * Exposes:
 *  - Version constants (`SURGICAL_CORE_VERSION` = "1.0.0")
 *  - Universal 8-Slot Multi-Modal Sensor HAL & Physical Transport Drivers (`ISensorDriver`, `Udp10GbeSensorDriver`, `ShmOrV4l2GmslCameraDriver`, `UdpTrackerForceBioDriver`)
 *  - Universal 6-PHY 64-Bit Actuator HAL & BAR0 FPGA Bus (`IActuatorDriver`, `ActuatorFramePacker`, `PackedActuatorFrame`, `IFPGABus`)
 *  - IEC 62304 / FDA 524B Cryptographic ONNX Bright-Line Container Guard (`OnnxContainerGuard`, `OnnxContainerManifest`)
 *  - Zero-PHI 64-Byte Circular Flight Recorder & Hash-Chained WAL Ledger (`BlackBox524BRecorder`, `BlackBox524BFrame`)
 *  - IEC 62304 Class C Real-Time Thread Pacer & Jitter Guard (`RealtimeThreadGuard`, `RealtimeThreadConfig`)
 *  - End-to-End Multi-Modal Procedure Profile Runner (`ProcedureProfileRunner`)
 *  - ABI-Stable C99/C11 OEM Partner SDK (`surgical_core/c_api/surgical_core_c.h`)
 */

#include "surgical_core/version.hpp"
#include "surgical_core/hal/sensor_driver.hpp"
#include "surgical_core/hal/physical_sensor_drivers.hpp"
#include "surgical_core/hal/telemetry_sink.hpp"
#include "surgical_core/hal/hal_driver_registry.hpp"
#include "surgical_core/hal/lab_sensor_adapters.hpp"
#include "surgical_core/hal/actuator_driver.hpp"
#include "surgical_core/robotics/robot_arm_driver_interface.hpp"
#include "surgical_core/ai/onnx_container_guard.hpp"
#include "surgical_core/safety/blackbox_524b.hpp"
#include "surgical_core/safety/realtime_thread_guard.hpp"
#include "surgical_core/benchmark/procedure_profile_runner.hpp"
#include "surgical_core/c_api/surgical_core_c.h"
