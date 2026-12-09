#!/usr/bin/env python3
"""Automated test suite for sc200-fat-runner and Mock SCPI TCP Oscilloscope Responder."""

from __future__ import annotations

import copy
import hashlib
import json
import socketserver
import subprocess
import sys
import tempfile
import threading
import unittest
from pathlib import Path

FAT_DIR = Path(__file__).resolve().parent.parent
if str(FAT_DIR) not in sys.path:
    sys.path.insert(0, str(FAT_DIR))

from sc200_fat_runner import HardwareProbeError, run_fat27
from schema_validator import SchemaValidationError, validate_fat_attestation
from scpi_oscilloscope import ScpiOscilloscopeClient


SAMPLE_WAVEFORM = b"TIME_S,CH1_FAULT_V,CH2_AOM_RF_V\n0.0e0,3.30,3.30\n1.0e-7,0.00,3.30\n3.9e-7,0.00,0.00\n"
SAMPLE_PNG = (
    b"\x89PNG\r\n\x1a\n"
    b"\x00\x00\x00\rIHDR\x00\x00\x00\x02\x00\x00\x00\x02\x08\x02\x00\x00\x00\xfd\xd4\x9as"
    b"\x00\x00\x00\x12IDATx\x9cc\xf8\xcf\xc0\xc0\x00\x00\x00\x00\x00\x00\x06\x00\x01\xde\xbc\x93\x99"
    b"\x00\x00\x00\x00IEND\xaeB`\x82"
)


def _ieee_block(payload: bytes) -> bytes:
    len_str = str(len(payload)).encode("ascii")
    return b"#" + str(len(len_str)).encode("ascii") + len_str + payload + b"\n"


class _MockScpiHandler(socketserver.StreamRequestHandler):
    delay_seconds_str = "3.90e-7"

    def handle(self) -> None:
        while True:
            raw = self.rfile.readline()
            if not raw:
                break
            cmd = raw.decode("ascii", errors="replace").strip()
            if cmd == "*IDN?":
                self.wfile.write(b"KEYSIGHT,DSOX3024T,MY55120987,07.50\n")
            elif cmd == ":MEASure:DELay?":
                self.wfile.write((self.delay_seconds_str + "\n").encode("ascii"))
            elif cmd == ":WAVeform:DATA?":
                self.wfile.write(_ieee_block(SAMPLE_WAVEFORM))
            elif cmd == ":DISPlay:DATA? PNG":
                self.wfile.write(_ieee_block(SAMPLE_PNG))
            else:
                self.wfile.write(b"ERR_UNKNOWN_CMD\n")
            self.wfile.flush()


class _ThreadedTcpServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True


class FatRunnerTestSuite(unittest.TestCase):
    def test_scpi_client_and_mock_responder(self) -> None:
        with _ThreadedTcpServer(("127.0.0.1", 0), _MockScpiHandler) as srv:
            port = srv.server_address[1]
            t = threading.Thread(target=srv.serve_forever, daemon=True)
            t.start()
            try:
                with ScpiOscilloscopeClient("127.0.0.1", port, timeout_s=2.0) as client:
                    cap = client.capture_saf01_shutoff()
                self.assertEqual(cap.idn, "KEYSIGHT,DSOX3024T,MY55120987,07.50")
                self.assertAlmostEqual(cap.fault_to_gate_shutoff_ns, 390.0, places=2)
                self.assertEqual(cap.waveform_bytes, SAMPLE_WAVEFORM)
                self.assertEqual(cap.waveform_sha256, hashlib.sha256(SAMPLE_WAVEFORM).hexdigest())
                self.assertEqual(cap.screenshot_png_bytes, SAMPLE_PNG)
                self.assertEqual(cap.screenshot_sha256, hashlib.sha256(SAMPLE_PNG).hexdigest())
            finally:
                srv.shutdown()

    def test_fat27_runner_with_mock_scpi_and_cli(self) -> None:
        with _ThreadedTcpServer(("127.0.0.1", 0), _MockScpiHandler) as srv:
            port = srv.server_address[1]
            t = threading.Thread(target=srv.serve_forever, daemon=True)
            t.start()
            try:
                with tempfile.TemporaryDirectory() as tmpdir:
                    out_json = Path(tmpdir) / "SC200-2026-0042_fat.json"
                    cli = FAT_DIR / "sc200-fat-runner"
                    proc = subprocess.run(
                        [
                            str(cli),
                            "--unit-sn", "SC200-2026-0042",
                            "--cm-facility", "CM-OTTAWA-01",
                            "--inspector-id", "QA-JANE",
                            "--simulate",
                            "--pcie-lanes", "4",
                            "--scpi-host", "127.0.0.1",
                            "--scpi-port", str(port),
                            "--output", str(out_json),
                        ],
                        capture_output=True,
                        text=True,
                        check=True,
                    )
                    self.assertIn("27/27", proc.stdout)
                    data = json.loads(out_json.read_text(encoding="utf-8"))
                    validate_fat_attestation(data)
                    self.assertEqual(data["execution_mode"], "SIMULATED_HAL")
                    self.assertEqual(data["silicon_identity"]["pcie_link_speed_gts"], 5.0)
                    self.assertEqual(data["silicon_identity"]["pcie_refclk_type"], "HCSL")
                    self.assertEqual(data["silicon_identity"]["artix7_dna_port_hex"], "0x1A2B3C4D5E6F789")
                    self.assertEqual(data["fat_measurements"]["hardware_loopback_suites_passed"], 27)
                    self.assertAlmostEqual(data["fat_measurements"]["fault_to_gate_shutoff_ns"], 390.0, places=2)
                    self.assertEqual(
                        data["fat_measurements"]["oscilloscope_screenshot_sha256"],
                        hashlib.sha256(SAMPLE_PNG).hexdigest(),
                    )
            finally:
                srv.shutdown()

    def test_live_mode_never_fakes_hardware_on_dev_host(self) -> None:
        with self.assertRaises(HardwareProbeError):
            run_fat27(
                unit_sn="SC200-2026-9999",
                cm_facility_id="CM-TEST",
                inspector_id="QA-TEST",
                simulate=False,
            )

    def test_schema_rejects_gen3_and_over_2000ns_and_efuse_and_partial_suites(self) -> None:
        valid = run_fat27(
            unit_sn="SC200-2026-0001",
            cm_facility_id="CM-OTTAWA",
            inspector_id="QA-1",
            simulate=True,
        )
        validate_fat_attestation(valid)

        # Reject PCIe Gen3 8.0 GT/s
        bad_gen3 = copy.deepcopy(valid)
        bad_gen3["silicon_identity"]["pcie_link_speed_gts"] = 8.0
        with self.assertRaises(SchemaValidationError):
            validate_fat_attestation(bad_gen3)

        # Reject SAF-01 > 2000 ns
        bad_timing = copy.deepcopy(valid)
        bad_timing["fat_measurements"]["fault_to_gate_shutoff_ns"] = 2001.5
        with self.assertRaises(SchemaValidationError):
            validate_fat_attestation(bad_timing)

        # Reject touched eFUSE
        bad_efuse = copy.deepcopy(valid)
        bad_efuse["silicon_identity"]["efuse_untouched_verified"] = False
        with self.assertRaises(SchemaValidationError):
            validate_fat_attestation(bad_efuse)

        # Reject < 27 passed suites
        bad_suites = copy.deepcopy(valid)
        bad_suites["fat_measurements"]["hardware_loopback_suites_passed"] = 26
        with self.assertRaises(SchemaValidationError):
            validate_fat_attestation(bad_suites)


if __name__ == "__main__":
    unittest.main(verbosity=2)
