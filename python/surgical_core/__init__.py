"""SurgicalCore OS v1.0 Python 3 OEM Partner SDK.

Zero-external-build-dependency `ctypes` binding to `libsurgical_core_c.{dylib,so}`,
exposing deterministic closed-loop multi-modal simulation/HIL execution, `SE(3)`
coordinate transforms, cryptographic Root-CA arming checks, 64-bit even-parity
actuator frame packing, and FDA Section 524B Zero-PHI compliance certificate export.
"""

from __future__ import annotations

import ctypes
import ctypes.util
from dataclasses import dataclass
from enum import IntEnum
import json
import os
from pathlib import Path
import sys
from typing import Any, Mapping, Optional, Sequence, Tuple, Union

__version__ = "1.0.0"

CANONICAL_PROFILES: Tuple[str, ...] = (
    "oct_laser_microablation",
    "ultrasound_hifu_ablation",
    "fluorescence_robot_resection",
    "ivus_ecg_pulsed_field",
)


class SCStatus(IntEnum):
    """ABI-stable status codes matching `sc_status_t` in `surgical_core_c.h`."""

    SC_OK = 0
    SC_ERR_INVALID_ARGUMENT = 1
    SC_ERR_BUFFER_TOO_SMALL = 2
    SC_ERR_JSON_PARSE = 3
    SC_ERR_PROFILE_NOT_FOUND = 4
    SC_ERR_NOT_LOADED = 5
    SC_ERR_NOT_ARMED = 6
    SC_ERR_CRYPTO_VETO = 7
    SC_ERR_BRIGHT_LINE_VETO = 8
    SC_ERR_INVALID_SE3_TRANSFORM = 9
    SC_ERR_SAFETY_VETO = 10
    SC_ERR_OUT_OF_MEMORY = 11
    SC_ERR_INTERNAL_EXCEPTION = 12


@dataclass(frozen=True)
class TickTelemetry:
    """Immutable Python representation of `sc_tick_telemetry_t`."""

    loop_latency_ms: float
    onnx_inference_ms: float
    min_sdf_um: int
    target_sensor_mm: Tuple[float, float, float]
    target_world_mm: Tuple[float, float, float]
    target_actuator_mm: Tuple[float, float, float]
    clamped_actuator_mm: Tuple[float, float, float]
    registration_residual_um: float
    max_registration_error_um: float
    primary_phy_id: int
    phy_submode: int
    actuation_gate: bool
    is_positive_margin: bool
    workspace_clamped: bool
    registration_veto_triggered: bool
    interlock_tripped: bool
    frame_parity_ok: bool
    ch_a: int
    ch_b: int
    ch_c: int
    packed_frame64: int
    blackbox_frames_recorded: int


class SurgicalCoreError(RuntimeError):
    """Raised whenever a SurgicalCore C ABI call returns a non-OK `sc_status_t`."""

    def __init__(
        self,
        status: Union[SCStatus, int],
        status_name: str,
        message: str,
        operation: str = "",
        telemetry: Optional[TickTelemetry] = None,
    ) -> None:
        try:
            self.status: Union[SCStatus, int] = SCStatus(int(status))
        except ValueError:
            self.status = int(status)
        self.status_name = status_name
        self.message = message
        self.operation = operation
        self.telemetry = telemetry
        prefix = f"[{operation}] " if operation else ""
        super().__init__(f"{prefix}{status_name} ({int(status)}): {message}")


class _CTickTelemetry(ctypes.Structure):
    _fields_ = [
        ("loop_latency_ms", ctypes.c_double),
        ("onnx_inference_ms", ctypes.c_double),
        ("min_sdf_um", ctypes.c_int32),
        ("target_sensor_mm", ctypes.c_float * 3),
        ("target_world_mm", ctypes.c_float * 3),
        ("target_actuator_mm", ctypes.c_float * 3),
        ("clamped_actuator_mm", ctypes.c_float * 3),
        ("registration_residual_um", ctypes.c_float),
        ("max_registration_error_um", ctypes.c_float),
        ("primary_phy_id", ctypes.c_uint8),
        ("phy_submode", ctypes.c_uint8),
        ("actuation_gate", ctypes.c_uint8),
        ("is_positive_margin", ctypes.c_uint8),
        ("workspace_clamped", ctypes.c_uint8),
        ("registration_veto_triggered", ctypes.c_uint8),
        ("interlock_tripped", ctypes.c_uint8),
        ("frame_parity_ok", ctypes.c_uint8),
        ("ch_a", ctypes.c_int16),
        ("ch_b", ctypes.c_int16),
        ("ch_c", ctypes.c_uint16),
        ("reserved_pad", ctypes.c_uint16),
        ("packed_frame64", ctypes.c_uint64),
        ("blackbox_frames_recorded", ctypes.c_uint64),
    ]

    def to_dataclass(self) -> TickTelemetry:
        return TickTelemetry(
            loop_latency_ms=float(self.loop_latency_ms),
            onnx_inference_ms=float(self.onnx_inference_ms),
            min_sdf_um=int(self.min_sdf_um),
            target_sensor_mm=(
                float(self.target_sensor_mm[0]),
                float(self.target_sensor_mm[1]),
                float(self.target_sensor_mm[2]),
            ),
            target_world_mm=(
                float(self.target_world_mm[0]),
                float(self.target_world_mm[1]),
                float(self.target_world_mm[2]),
            ),
            target_actuator_mm=(
                float(self.target_actuator_mm[0]),
                float(self.target_actuator_mm[1]),
                float(self.target_actuator_mm[2]),
            ),
            clamped_actuator_mm=(
                float(self.clamped_actuator_mm[0]),
                float(self.clamped_actuator_mm[1]),
                float(self.clamped_actuator_mm[2]),
            ),
            registration_residual_um=float(self.registration_residual_um),
            max_registration_error_um=float(self.max_registration_error_um),
            primary_phy_id=int(self.primary_phy_id),
            phy_submode=int(self.phy_submode),
            actuation_gate=bool(self.actuation_gate),
            is_positive_margin=bool(self.is_positive_margin),
            workspace_clamped=bool(self.workspace_clamped),
            registration_veto_triggered=bool(self.registration_veto_triggered),
            interlock_tripped=bool(self.interlock_tripped),
            frame_parity_ok=bool(self.frame_parity_ok),
            ch_a=int(self.ch_a),
            ch_b=int(self.ch_b),
            ch_c=int(self.ch_c),
            packed_frame64=int(self.packed_frame64),
            blackbox_frames_recorded=int(self.blackbox_frames_recorded),
        )


_LIB_CACHE: dict[str, ctypes.CDLL] = {}


def _candidate_library_names() -> Tuple[str, ...]:
    if sys.platform == "darwin":
        return ("libsurgical_core_c.dylib", "libsurgical_core_c.1.dylib", "libsurgical_core_c.so")
    if sys.platform.startswith("win"):
        return ("surgical_core_c.dll", "libsurgical_core_c.dll")
    return ("libsurgical_core_c.so", "libsurgical_core_c.so.1", "libsurgical_core_c.dylib")


def discover_surgical_core_c_library(explicit_path: Optional[Union[str, os.PathLike[str]]] = None) -> Path:
    """Locates `libsurgical_core_c.{dylib,so}` via env var, build tree, or installed SDK prefix."""
    if explicit_path is not None:
        p = Path(explicit_path).expanduser().resolve()
        if p.is_file():
            return p
        raise FileNotFoundError(f"Explicit SurgicalCore C library not found: {p}")

    env_path = os.environ.get("SURGICAL_CORE_C_LIB", "").strip()
    if env_path:
        p = Path(env_path).expanduser().resolve()
        if p.is_file():
            return p
        raise FileNotFoundError(f"SURGICAL_CORE_C_LIB points to missing file: {p}")

    pkg_dir = Path(__file__).resolve().parent
    repo_root = pkg_dir.parent.parent
    names = _candidate_library_names()

    search_dirs = [
        pkg_dir,
        repo_root / "build" / "src" / "c_api",
        repo_root / "build" / "lib",
        repo_root / "build",
        repo_root / "build_phase4" / "c_api",
        repo_root / "build_phase4" / "src" / "c_api",
        repo_root / "build_phase4",
        repo_root / "install" / "lib",
        Path(sys.prefix) / "lib",
        Path("/usr/local/lib"),
        Path("/opt/surgical_core/lib"),
        Path("/opt/homebrew/lib"),
    ]

    for directory in search_dirs:
        for lib_name in names:
            candidate = directory / lib_name
            if candidate.is_file():
                return candidate.resolve()

    found_sys = ctypes.util.find_library("surgical_core_c")
    if found_sys:
        p = Path(found_sys)
        if p.is_file():
            return p.resolve()

    raise FileNotFoundError(
        "Unable to locate libsurgical_core_c.{dylib,so}. Set SURGICAL_CORE_C_LIB or build/install SurgicalCore C SDK."
    )


def _bind_signatures(lib: ctypes.CDLL) -> ctypes.CDLL:
    lib.sc_status_string.argtypes = [ctypes.c_int]
    lib.sc_status_string.restype = ctypes.c_char_p

    lib.sc_last_error_message.argtypes = []
    lib.sc_last_error_message.restype = ctypes.c_char_p

    lib.sc_sdk_version.argtypes = []
    lib.sc_sdk_version.restype = ctypes.c_char_p

    lib.sc_appliance_create.argtypes = []
    lib.sc_appliance_create.restype = ctypes.c_void_p

    lib.sc_appliance_destroy.argtypes = [ctypes.c_void_p]
    lib.sc_appliance_destroy.restype = None

    lib.sc_clear_trusted_authorities.argtypes = []
    lib.sc_clear_trusted_authorities.restype = ctypes.c_int

    lib.sc_enroll_trusted_signer_pem.argtypes = [ctypes.c_char_p]
    lib.sc_enroll_trusted_signer_pem.restype = ctypes.c_int

    lib.sc_load_canonical_profile.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    lib.sc_load_canonical_profile.restype = ctypes.c_int

    lib.sc_load_workstation_packet_json.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    lib.sc_load_workstation_packet_json.restype = ctypes.c_int

    lib.sc_set_world_to_actuator_se3.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float)]
    lib.sc_set_world_to_actuator_se3.restype = ctypes.c_int

    lib.sc_set_max_registration_error_um.argtypes = [ctypes.c_void_p, ctypes.c_float]
    lib.sc_set_max_registration_error_um.restype = ctypes.c_int

    lib.sc_configure_and_arm.argtypes = [ctypes.c_void_p]
    lib.sc_configure_and_arm.restype = ctypes.c_int

    lib.sc_step_closed_loop_tick.argtypes = [ctypes.c_void_p, ctypes.POINTER(_CTickTelemetry)]
    lib.sc_step_closed_loop_tick.restype = ctypes.c_int

    lib.sc_inject_registration_residual_um.argtypes = [ctypes.c_void_p, ctypes.c_float]
    lib.sc_inject_registration_residual_um.restype = ctypes.c_int

    lib.sc_export_524b_certificate_json.argtypes = [
        ctypes.c_void_p,
        ctypes.c_char_p,
        ctypes.c_size_t,
        ctypes.POINTER(ctypes.c_size_t),
    ]
    lib.sc_export_524b_certificate_json.restype = ctypes.c_int

    lib.sc_pack_actuator_frame64.argtypes = [
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_bool,
        ctypes.c_uint8,
        ctypes.c_int16,
        ctypes.c_int16,
        ctypes.c_int16,
    ]
    lib.sc_pack_actuator_frame64.restype = ctypes.c_uint64

    lib.sc_verify_actuator_frame_parity.argtypes = [ctypes.c_uint64]
    lib.sc_verify_actuator_frame_parity.restype = ctypes.c_int

    return lib


def load_surgical_core_c_library(explicit_path: Optional[Union[str, os.PathLike[str]]] = None) -> ctypes.CDLL:
    """Loads and caches the ABI-bound `ctypes.CDLL` handle for `libsurgical_core_c`."""
    resolved = str(discover_surgical_core_c_library(explicit_path))
    cached = _LIB_CACHE.get(resolved)
    if cached is not None:
        return cached
    lib = _bind_signatures(ctypes.CDLL(resolved))
    _LIB_CACHE[resolved] = lib
    return lib


def _check_status(
    lib: ctypes.CDLL,
    raw_status: int,
    operation: str,
    telemetry: Optional[TickTelemetry] = None,
) -> None:
    if raw_status == int(SCStatus.SC_OK):
        return
    raw_name = lib.sc_status_string(raw_status)
    status_name = raw_name.decode("utf-8", errors="replace") if raw_name else f"SC_STATUS_{raw_status}"
    raw_msg = lib.sc_last_error_message()
    msg = raw_msg.decode("utf-8", errors="replace") if raw_msg else "Unknown C SDK error"
    raise SurgicalCoreError(raw_status, status_name, msg, operation=operation, telemetry=telemetry)


def sdk_version(lib_path: Optional[Union[str, os.PathLike[str]]] = None) -> str:
    """Returns the native `libsurgical_core_c` semantic version string."""
    lib = load_surgical_core_c_library(lib_path)
    raw = lib.sc_sdk_version()
    return raw.decode("utf-8") if raw else ""


def clear_trusted_authorities(lib_path: Optional[Union[str, os.PathLike[str]]] = None) -> None:
    """Clears all pinned Root-CA certificates and signer public keys in the native trust ring."""
    lib = load_surgical_core_c_library(lib_path)
    st = lib.sc_clear_trusted_authorities()
    _check_status(lib, st, "sc_clear_trusted_authorities")


def enroll_trusted_signer_pem(
    pubkey_or_ca_pem: str,
    lib_path: Optional[Union[str, os.PathLike[str]]] = None,
) -> None:
    """Enrolls a PEM-encoded ECDSA P-256 public key or X.509v3 Root-CA certificate."""
    if not isinstance(pubkey_or_ca_pem, str):
        raise TypeError("pubkey_or_ca_pem must be a str")
    lib = load_surgical_core_c_library(lib_path)
    st = lib.sc_enroll_trusted_signer_pem(pubkey_or_ca_pem.encode("utf-8"))
    _check_status(lib, st, "sc_enroll_trusted_signer_pem")


def pack_actuator_frame64(
    phy_id: int,
    submode: int,
    gate: bool,
    seq4: int,
    ch_a: int,
    ch_b: int,
    ch_c: int,
    lib_path: Optional[Union[str, os.PathLike[str]]] = None,
) -> int:
    """Packs a 64-bit multi-PHY BAR0 FIFO actuator frame with MSB even parity."""
    lib = load_surgical_core_c_library(lib_path)
    return int(
        lib.sc_pack_actuator_frame64(
            int(phy_id) & 0xFF,
            int(submode) & 0xFF,
            bool(gate),
            int(seq4) & 0xFF,
            int(ch_a),
            int(ch_b),
            int(ch_c),
        )
    )


def verify_actuator_frame_parity(
    raw_frame: int,
    lib_path: Optional[Union[str, os.PathLike[str]]] = None,
) -> bool:
    """Verifies 64-bit even parity across bits [63:0] (`popcount(raw_frame) % 2 == 0`)."""
    lib = load_surgical_core_c_library(lib_path)
    return bool(lib.sc_verify_actuator_frame_parity(int(raw_frame) & 0xFFFFFFFFFFFFFFFF))


class SurgicalCoreAppliance:
    """Context-managed OEM runtime handle wrapping `sc_appliance_handle_t*`."""

    def __init__(self, lib_path: Optional[Union[str, os.PathLike[str]]] = None) -> None:
        self._lib = load_surgical_core_c_library(lib_path)
        handle = self._lib.sc_appliance_create()
        if not handle:
            raw_msg = self._lib.sc_last_error_message()
            msg = raw_msg.decode("utf-8", errors="replace") if raw_msg else "sc_appliance_create returned NULL"
            raise SurgicalCoreError(
                SCStatus.SC_ERR_OUT_OF_MEMORY,
                "SC_ERR_OUT_OF_MEMORY",
                msg,
                operation="sc_appliance_create",
            )
        self._handle: Optional[int] = int(handle)

    def __enter__(self) -> "SurgicalCoreAppliance":
        return self

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass

    def close(self) -> None:
        """Releases the underlying native `sc_appliance_handle_t*` (idempotent)."""
        if getattr(self, "_handle", None):
            self._lib.sc_appliance_destroy(ctypes.c_void_p(self._handle))
            self._handle = None

    def _require_handle(self) -> ctypes.c_void_p:
        if not self._handle:
            raise SurgicalCoreError(
                SCStatus.SC_ERR_INVALID_ARGUMENT,
                "SC_ERR_INVALID_ARGUMENT",
                "SurgicalCoreAppliance handle has already been closed",
                operation="SurgicalCoreAppliance",
            )
        return ctypes.c_void_p(self._handle)

    @property
    def version(self) -> str:
        raw = self._lib.sc_sdk_version()
        return raw.decode("utf-8") if raw else ""

    def clear_trusted_authorities(self) -> None:
        st = self._lib.sc_clear_trusted_authorities()
        _check_status(self._lib, st, "sc_clear_trusted_authorities")

    def enroll_trusted_signer_pem(self, pubkey_or_ca_pem: str) -> None:
        if not isinstance(pubkey_or_ca_pem, str):
            raise TypeError("pubkey_or_ca_pem must be a str")
        st = self._lib.sc_enroll_trusted_signer_pem(pubkey_or_ca_pem.encode("utf-8"))
        _check_status(self._lib, st, "sc_enroll_trusted_signer_pem")

    def load_canonical_profile(self, profile_id: str) -> None:
        """Loads one of the 4 canonical multi-modal procedure profiles by ID."""
        if not isinstance(profile_id, str):
            raise TypeError("profile_id must be a str")
        st = self._lib.sc_load_canonical_profile(self._require_handle(), profile_id.encode("utf-8"))
        _check_status(self._lib, st, "sc_load_canonical_profile")

    def load_workstation_packet_json(self, packet: Union[str, Mapping[str, Any]]) -> None:
        """Loads and validates a WorkstationProfilePacket v2.0 JSON string or Python mapping."""
        if isinstance(packet, Mapping):
            json_str = json.dumps(packet)
        elif isinstance(packet, str):
            json_str = packet
        else:
            raise TypeError("packet must be a JSON str or Mapping")
        st = self._lib.sc_load_workstation_packet_json(self._require_handle(), json_str.encode("utf-8"))
        _check_status(self._lib, st, "sc_load_workstation_packet_json")

    def set_world_to_actuator_se3(
        self,
        mat4x4: Union[Sequence[float], Sequence[Sequence[float]]],
    ) -> None:
        """Configures calibrated rigid `SE(3)` `T_world_to_actuator` (flat 16 floats or 4x4 nested sequence)."""
        flat: list[float] = []
        if len(mat4x4) == 4 and hasattr(mat4x4[0], "__len__"):
            for row in mat4x4:  # type: ignore[assignment]
                if len(row) != 4:  # type: ignore[arg-type]
                    raise ValueError("Nested SE(3) matrix must have shape 4x4")
                flat.extend(float(x) for x in row)  # type: ignore[union-attr]
        else:
            flat = [float(x) for x in mat4x4]  # type: ignore[arg-type]

        if len(flat) != 16:
            raise ValueError(f"SE(3) transform requires exactly 16 row-major floats, got {len(flat)}")

        c_mat = (ctypes.c_float * 16)(*flat)
        st = self._lib.sc_set_world_to_actuator_se3(self._require_handle(), c_mat)
        _check_status(self._lib, st, "sc_set_world_to_actuator_se3")

    def set_max_registration_error_um(self, max_err_um: float) -> None:
        """Sets the maximum allowed 3D registration residual ceiling (in microns)."""
        st = self._lib.sc_set_max_registration_error_um(self._require_handle(), ctypes.c_float(float(max_err_um)))
        _check_status(self._lib, st, "sc_set_max_registration_error_um")

    def configure_and_arm(self) -> None:
        """Validates cryptographic ONNX Bright-Line guards and arms the closed-loop runtime."""
        st = self._lib.sc_configure_and_arm(self._require_handle())
        _check_status(self._lib, st, "sc_configure_and_arm")

    def step_tick(self) -> TickTelemetry:
        """Executes a single deterministic closed-loop tick and returns `TickTelemetry`."""
        c_telem = _CTickTelemetry()
        st = self._lib.sc_step_closed_loop_tick(self._require_handle(), ctypes.byref(c_telem))
        telem = c_telem.to_dataclass()
        _check_status(self._lib, st, "sc_step_closed_loop_tick", telemetry=telem)
        return telem

    def inject_registration_residual_um(self, err_um: float) -> None:
        """Injects a synthetic registration residual error (in microns) to test SAF-01 interlock cutoff."""
        st = self._lib.sc_inject_registration_residual_um(self._require_handle(), ctypes.c_float(float(err_um)))
        _check_status(self._lib, st, "sc_inject_registration_residual_um")

    def export_524b_certificate(self) -> str:
        """Exports the Zero-PHI ISO 14971 / IEC 62304 / FDA Section 524B JSON compliance certificate."""
        h = self._require_handle()
        required = ctypes.c_size_t(0)
        st = self._lib.sc_export_524b_certificate_json(h, None, 0, ctypes.byref(required))
        _check_status(self._lib, st, "sc_export_524b_certificate_json[query_size]")

        buf_cap = max(int(required.value), 64)
        buf = ctypes.create_string_buffer(buf_cap)
        written = ctypes.c_size_t(0)
        st = self._lib.sc_export_524b_certificate_json(h, buf, buf_cap, ctypes.byref(written))
        _check_status(self._lib, st, "sc_export_524b_certificate_json[copy]")
        return buf.raw[: int(written.value)].decode("utf-8")

    def export_524b_certificate_dict(self) -> dict[str, Any]:
        """Exports and parses the FDA Section 524B compliance certificate as a Python dict."""
        return json.loads(self.export_524b_certificate())


__all__ = [
    "CANONICAL_PROFILES",
    "SCStatus",
    "SurgicalCoreAppliance",
    "SurgicalCoreError",
    "TickTelemetry",
    "__version__",
    "clear_trusted_authorities",
    "discover_surgical_core_c_library",
    "enroll_trusted_signer_pem",
    "load_surgical_core_c_library",
    "pack_actuator_frame64",
    "sdk_version",
    "verify_actuator_frame_parity",
]
