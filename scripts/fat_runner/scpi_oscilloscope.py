"""SCPI TCP Oscilloscope Client for SC-200 Stage-8A SAF-01 Timing Capture."""

from __future__ import annotations

import hashlib
import socket
from dataclasses import dataclass
from typing import Optional


@dataclass
class ScpiCaptureResult:
    idn: str
    fault_to_gate_shutoff_ns: float
    waveform_bytes: bytes
    waveform_sha256: str
    screenshot_png_bytes: bytes
    screenshot_sha256: str


class ScpiOscilloscopeClient:
    """Raw TCP SCPI client supporting *IDN?, :MEASure:DELay?, :WAVeform:DATA?, and PNG screenshot capture."""

    def __init__(self, host: str, port: int = 5025, timeout_s: float = 3.0) -> None:
        self.host = host
        self.port = port
        self.timeout_s = timeout_s
        self._sock: Optional[socket.socket] = None

    def __enter__(self) -> "ScpiOscilloscopeClient":
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def connect(self) -> None:
        self._sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
        self._sock.settimeout(self.timeout_s)

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def _recv_exact(self, n: int) -> bytes:
        assert self._sock is not None
        chunks = bytearray()
        while len(chunks) < n:
            part = self._sock.recv(n - len(chunks))
            if not part:
                raise ConnectionError("SCPI socket closed unexpectedly while reading payload")
            chunks.extend(part)
        return bytes(chunks)

    def _recv_line(self) -> bytes:
        assert self._sock is not None
        buf = bytearray()
        while True:
            b = self._sock.recv(1)
            if not b:
                if buf:
                    break
                raise ConnectionError("SCPI socket closed before newline")
            if b == b"\n":
                break
            if b != b"\r":
                buf.extend(b)
        return bytes(buf)

    def _recv_ieee488_or_line(self) -> bytes:
        assert self._sock is not None
        first = self._recv_exact(1)
        if first == b"#":
            ndigits_b = self._recv_exact(1)
            if not ndigits_b.isdigit():
                raise ValueError(f"Invalid IEEE 488.2 block header digit: {ndigits_b!r}")
            ndigits = int(ndigits_b.decode("ascii"))
            if ndigits == 0:
                # Indefinite block ends at newline
                return self._recv_line()
            length = int(self._recv_exact(ndigits).decode("ascii"))
            payload = self._recv_exact(length)
            # Consume trailing newline if present
            self._sock.settimeout(0.2)
            try:
                tail = self._sock.recv(1)
                if tail and tail != b"\n":
                    pass
            except socket.timeout:
                pass
            finally:
                self._sock.settimeout(self.timeout_s)
            return payload
        return first + self._recv_line()

    def query_text(self, cmd: str) -> str:
        if self._sock is None:
            raise RuntimeError("SCPI client is not connected")
        self._sock.sendall((cmd.strip() + "\n").encode("ascii"))
        return self._recv_line().decode("utf-8", errors="replace").strip()

    def query_binary(self, cmd: str) -> bytes:
        if self._sock is None:
            raise RuntimeError("SCPI client is not connected")
        self._sock.sendall((cmd.strip() + "\n").encode("ascii"))
        return self._recv_ieee488_or_line()

    def capture_saf01_shutoff(self) -> ScpiCaptureResult:
        idn = self.query_text("*IDN?")
        delay_raw = self.query_text(":MEASure:DELay?")
        delay_s = float(delay_raw)
        # SCPI :MEASure:DELay? returns seconds (e.g. 3.80e-7 -> 380 ns); if > 1e-3 assume ns already? No: standard SCPI returns seconds; handle > 1e-2 as ns?
        # Standard IEEE/Keysight/Tektronix :MEASure:DELay? always returns seconds.
        delay_ns = delay_s * 1e9 if delay_s < 0.01 else delay_s

        waveform_bytes = self.query_binary(":WAVeform:DATA?")
        screenshot_bytes = self.query_binary(":DISPlay:DATA? PNG")
        return ScpiCaptureResult(
            idn=idn,
            fault_to_gate_shutoff_ns=round(delay_ns, 3),
            waveform_bytes=waveform_bytes,
            waveform_sha256=hashlib.sha256(waveform_bytes).hexdigest(),
            screenshot_png_bytes=screenshot_bytes,
            screenshot_sha256=hashlib.sha256(screenshot_bytes).hexdigest(),
        )
