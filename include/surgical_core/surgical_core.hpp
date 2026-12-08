#pragma once

/**
 * @file surgical_core.hpp
 * @brief SurgicalCore OS™ v1.0 Public Multi-Modal SDK Master Umbrella Header.
 *
 * Exposes:
 *  - Version constants (`SURGICAL_CORE_VERSION` = "1.0.0")
 *  - Universal 8-Slot Multi-Modal Sensor HAL (`ISensorDriver`, `IVirtualSensorTwin`, `SensorFrameHeader`, `SensorMultiplexerRing`)
 *  - Universal 6-PHY 64-Bit Actuator HAL & BAR0 FPGA Bus (`IActuatorDriver`, `ActuatorFramePacker`, `PackedActuatorFrame`, `IFPGABus`)
 *  - IEC 62304 / FDA 524B Cryptographic ONNX Bright-Line Container Guard (`OnnxContainerGuard`, `OnnxContainerManifest`)
 *  - Zero-PHI 64-Byte Circular Flight Recorder & Hash-Chained Ledger (`BlackBox524BRecorder`, `BlackBox524BFrame`)
 */

#include "surgical_core/version.hpp"
#include "surgical_core/hal/sensor_driver.hpp"
#include "surgical_core/hal/actuator_driver.hpp"
#include "surgical_core/ai/onnx_container_guard.hpp"
#include "surgical_core/safety/blackbox_524b.hpp"
#include "surgical_core/benchmark/procedure_profile_runner.hpp"
