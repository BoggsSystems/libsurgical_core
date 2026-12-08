#ifndef SURGICAL_CORE_C_API_SURGICAL_CORE_C_H_
#define SURGICAL_CORE_C_API_SURGICAL_CORE_C_H_

/**
 * @file surgical_core_c.h
 * @brief SurgicalCore OS v1.0 ABI-Stable C99/C11 OEM Partner SDK.
 *
 * Pure C ABI boundary with zero C++ STL types in public signatures, deterministic
 * thread-local error diagnostics, and full exception-firewall isolation across all
 * entrypoints for C, Rust, and Python 3 (`ctypes`) OEM integrations.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) || defined(__CYGWIN__)
  #if defined(SURGICAL_CORE_C_BUILDING_DLL)
    #define SC_C_API __declspec(dllexport)
  #elif defined(SURGICAL_CORE_C_USING_DLL)
    #define SC_C_API __declspec(dllimport)
  #else
    #define SC_C_API
  #endif
#elif defined(__GNUC__) || defined(__clang__)
  #define SC_C_API __attribute__((visibility("default")))
#else
  #define SC_C_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum sanity bound (64 MiB) for caller-supplied export buffer capacities. */
#define SC_MAX_EXPORT_BUFFER_CAP ((size_t)(64ULL * 1024ULL * 1024ULL))

/** Maximum accepted WorkstationProfilePacket v2.0 JSON payload size (1 MiB). */
#define SC_MAX_PROFILE_JSON_BYTES ((size_t)(1024ULL * 1024ULL))

/** Maximum accepted JSON bracket/brace nesting depth across the C ABI boundary. */
#define SC_MAX_PROFILE_JSON_DEPTH 64U

/** Opaque appliance runtime handle owning an isolated ProcedureProfileRunner instance. */
typedef struct sc_appliance_handle sc_appliance_handle_t;

/** Explicit ABI-stable status codes returned by all fallible C SDK operations. */
typedef enum sc_status_e {
    SC_OK                        = 0,
    SC_ERR_INVALID_ARGUMENT      = 1,
    SC_ERR_BUFFER_TOO_SMALL      = 2,
    SC_ERR_JSON_PARSE            = 3,
    SC_ERR_PROFILE_NOT_FOUND     = 4,
    SC_ERR_NOT_LOADED            = 5,
    SC_ERR_NOT_ARMED             = 6,
    SC_ERR_CRYPTO_VETO           = 7,
    SC_ERR_BRIGHT_LINE_VETO      = 8,
    SC_ERR_INVALID_SE3_TRANSFORM = 9,
    SC_ERR_SAFETY_VETO           = 10,
    SC_ERR_OUT_OF_MEMORY         = 11,
    SC_ERR_INTERNAL_EXCEPTION    = 12
} sc_status_t;

/**
 * @brief Deterministic per-tick closed-loop kinematics, actuation, and safety telemetry.
 *
 * Populated on both nominal ticks (`SC_OK`) and safety-vetoed ticks (`SC_ERR_SAFETY_VETO`)
 * so callers can inspect the exact tripped interlock state and blanked frame word.
 */
typedef struct sc_tick_telemetry_s {
    double   loop_latency_ms;
    double   onnx_inference_ms;
    int32_t  min_sdf_um;
    float    target_sensor_mm[3];
    float    target_world_mm[3];
    float    target_actuator_mm[3];
    float    clamped_actuator_mm[3];
    float    registration_residual_um;
    float    max_registration_error_um;
    uint8_t  primary_phy_id;
    uint8_t  phy_submode;
    uint8_t  actuation_gate;
    uint8_t  is_positive_margin;
    uint8_t  workspace_clamped;
    uint8_t  registration_veto_triggered;
    uint8_t  interlock_tripped;
    uint8_t  frame_parity_ok;
    int16_t  ch_a;
    int16_t  ch_b;
    uint16_t ch_c;
    uint16_t reserved_pad;
    uint64_t packed_frame64;
    uint64_t blackbox_frames_recorded;
} sc_tick_telemetry_t;

/* -------------------------------------------------------------------------- */
/* Diagnostics & Lifecycle                                                    */
/* -------------------------------------------------------------------------- */

/** Returns the semantic string identifier for an `sc_status_t` enum value. */
SC_C_API const char* sc_status_string(sc_status_t status);

/** Returns the thread-local human-readable diagnostic string from the last failed call on this thread. */
SC_C_API const char* sc_last_error_message(void);

/** Returns the NUL-terminated SurgicalCore OS SDK semantic version string (e.g. "1.0.0"). */
SC_C_API const char* sc_sdk_version(void);

/** Allocates and initializes an isolated SurgicalCore appliance runtime instance. Returns NULL on OOM. */
SC_C_API sc_appliance_handle_t* sc_appliance_create(void);

/** Destroys an appliance runtime instance and releases all underlying HAL/AI/524B resources (NULL-safe). */
SC_C_API void sc_appliance_destroy(sc_appliance_handle_t* handle);

/* -------------------------------------------------------------------------- */
/* Cryptographic Trust & WorkstationProfilePacket v2.0 Configuration          */
/* -------------------------------------------------------------------------- */

/** Clears all pinned Root-CA certificates and signer public keys from the process trust store. */
SC_C_API sc_status_t sc_clear_trusted_authorities(void);

/**
 * @brief Enrolls a PEM-encoded ECDSA P-256 public key or X.509v3 Root-CA certificate into the trust ring.
 *
 * Once at least one trusted signer/CA is enrolled, `sc_configure_and_arm()` enforces mandatory
 * cryptographic pinning against the enrolled key ring (`SC_ERR_CRYPTO_VETO` on unsigned or untrusted packets).
 */
SC_C_API sc_status_t sc_enroll_trusted_signer_pem(const char* pubkey_or_ca_pem);

/** Loads one of the 4 canonical multi-modal profiles by ID (e.g. "oct_laser_microablation"). */
SC_C_API sc_status_t sc_load_canonical_profile(
    sc_appliance_handle_t* handle,
    const char* profile_id);

/** Parses and validates a WorkstationProfilePacket v2.0 JSON string with bounded depth/size guards. */
SC_C_API sc_status_t sc_load_workstation_packet_json(
    sc_appliance_handle_t* handle,
    const char* json_str);

/* -------------------------------------------------------------------------- */
/* SE(3) Kinematics & Registration Safety Envelope                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief Configures calibrated rigid `SE(3)` `T_world_to_actuator` (16 floats, row-major 4x4, translation in mm).
 *
 * Validates finiteness, rigid `SO(3)` orthonormality (`R^T * R = I`, `det(R) = +1`), and bottom row `[0, 0, 0, 1]`.
 */
SC_C_API sc_status_t sc_set_world_to_actuator_se3(
    sc_appliance_handle_t* handle,
    const float mat4x4_row_major[16]);

/** Sets the maximum allowed 3D registration residual ceiling (in microns, > 0) before SAF-01 interlock cutoff. */
SC_C_API sc_status_t sc_set_max_registration_error_um(
    sc_appliance_handle_t* handle,
    float max_err_um);

/* -------------------------------------------------------------------------- */
/* Arming, Deterministic Closed-Loop Pacing & Fault Injection                 */
/* -------------------------------------------------------------------------- */

/** Validates ONNX container cryptographic guards, initializes zero-TOCTOU inference, and arms BAR0 safety registers. */
SC_C_API sc_status_t sc_configure_and_arm(sc_appliance_handle_t* handle);

/**
 * @brief Executes one deterministic closed-loop tick (Sensor Fusion -> 3D ONNX -> SE(3) -> 64-bit PHY -> 524B).
 *
 * If a registration residual fault or SAF-01 hardware interlock trips, `*out_telemetry` is still populated
 * with the blanked actuation state (`actuation_gate == 0`) and `SC_ERR_SAFETY_VETO` is returned.
 */
SC_C_API sc_status_t sc_step_closed_loop_tick(
    sc_appliance_handle_t* handle,
    sc_tick_telemetry_t* out_telemetry);

/** Injects a synthetic 3D registration residual error (in microns, >= 0) for HIL safety veto verification. */
SC_C_API sc_status_t sc_inject_registration_residual_um(
    sc_appliance_handle_t* handle,
    float err_um);

/* -------------------------------------------------------------------------- */
/* FDA Section 524B Zero-PHI Forensic Audit Certificate Export                */
/* -------------------------------------------------------------------------- */

/**
 * @brief Exports the self-verifying Zero-PHI ISO 14971 / IEC 62304 / FDA 524B JSON compliance certificate.
 *
 * Size-query mode: pass `out_buf == NULL` and `buf_cap == 0` with non-NULL `out_written` to receive
 * the required buffer capacity (including trailing NUL terminator) in `*out_written` and return `SC_OK`.
 * Copy mode: pass non-NULL `out_buf` and `buf_cap` (`1 <= buf_cap <= SC_MAX_EXPORT_BUFFER_CAP`).
 * If `buf_cap < json_len + 1`, sets `*out_written = json_len + 1` (if non-NULL) and returns `SC_ERR_BUFFER_TOO_SMALL`.
 * On success, writes NUL-terminated JSON to `out_buf`, sets `*out_written = json_len` (excluding NUL), and returns `SC_OK`.
 */
SC_C_API sc_status_t sc_export_524b_certificate_json(
    sc_appliance_handle_t* handle,
    char* out_buf,
    size_t buf_cap,
    size_t* out_written);

/* -------------------------------------------------------------------------- */
/* Universal 64-Bit Even-Parity Actuator Wire-Frame Helpers                   */
/* -------------------------------------------------------------------------- */

/**
 * @brief Packs a 64-bit multi-PHY BAR0 FIFO actuator frame matching `sc_pkg::actuator_frame_t` with MSB even parity.
 */
SC_C_API uint64_t sc_pack_actuator_frame64(
    uint8_t phy_id,
    uint8_t submode,
    bool gate,
    uint8_t seq4,
    int16_t ch_a,
    int16_t ch_b,
    int16_t ch_c);

/**
 * @brief Verifies IEEE/RTL 64-bit even parity across bits [63:0] (`popcount(raw_frame) % 2 == 0`).
 * @return 1 if parity is valid (even popcount), 0 if corrupted (odd popcount).
 */
SC_C_API int sc_verify_actuator_frame_parity(uint64_t raw_frame);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* SURGICAL_CORE_C_API_SURGICAL_CORE_C_H_ */
