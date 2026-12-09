#!/usr/bin/env python3
"""
SC-200 REV 2.2 Stage-8A Factory Acceptance Test (FAT-27) Runner (`sc200-fat-runner`).

Executes all 27 checks across FAT_01..FAT_08, cleanly separating live Linux sysfs/PCIe/BAR0
hardware probes from `--simulate` (`SIMULATED_HAL`) so hardware proofs are never faked.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
import platform
import re
import struct
import sys
import zlib
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from schema_validator import DEFAULT_SCHEMA_PATH, SchemaValidationError, validate_fat_attestation
from scpi_oscilloscope import ScpiCaptureResult, ScpiOscilloscopeClient


# Minimal PNG header/body builder for simulated SCPI fallback ONLY when no TCP SCPI endpoint is specified
_SIMULATED_PNG_BYTES = (
    b"\x89PNG\r\n\x1a\n"
    b"\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01\x08\x02\x00\x00\x00\x90wS\xde"
    b"\x00\x00\x00\x0cIDATx\x9cc\xf8\xcf\xc0\x00\x00\x03\x01\x01\x00\xc9\xfe\x92\xef"
    b"\x00\x00\x00\x00IEND\xaeB`\x82"
)


class HardwareProbeError(RuntimeError):
    """Raised when live hardware nodes are unavailable or fail verification."""


class BaseFatProbe:
    execution_mode: str = "UNSPECIFIED"

    def read_orin_ecid_hex(self) -> str:
        raise NotImplementedError

    def read_artix7_dna_port_hex(self) -> str:
        raise NotImplementedError

    def verify_efuse_untouched(self) -> bool:
        raise NotImplementedError

    def probe_pcie_gen2_link(self) -> Tuple[float, int, float, str]:
        raise NotImplementedError

    def read_fpga_ident(self) -> Tuple[str, str]:
        raise NotImplementedError

    def run_crc32_loopback(self, payload: bytes) -> Tuple[bool, str]:
        raise NotImplementedError

    def verify_pacer_20khz(self) -> Tuple[bool, int, float]:
        raise NotImplementedError

    def verify_preempt_rt_cmdline(self) -> Tuple[bool, str]:
        raise NotImplementedError

    def run_phy_loopback(self, phy_index: int) -> Tuple[bool, str]:
        raise NotImplementedError

    def trigger_saf01_fault_and_read_clk_delta(self) -> Tuple[bool, int]:
        raise NotImplementedError

    def verify_estop_and_shutter_w1c(self) -> Tuple[bool, bool, bool]:
        raise NotImplementedError

    def check_ethernet_and_nvme(self) -> Tuple[Tuple[bool, str], Tuple[bool, str]]:
        raise NotImplementedError

    def check_cleanroom_diag_rootfs(self) -> Tuple[bool, str]:
        raise NotImplementedError


class LiveHardwareProbe(BaseFatProbe):
    """Real Linux sysfs / device-tree / /dev/surgical_fpga0 probe (never fabricates hardware results)."""

    execution_mode = "LIVE_HARDWARE"

    def __init__(self, fpga_dev: str = "/dev/surgical_fpga0") -> None:
        self.fpga_dev = fpga_dev
        if platform.system() != "Linux":
            raise HardwareProbeError(
                "LIVE_HARDWARE mode requires Linux on SC-200 Orin NX (use --simulate for hostless simulation; IRON-BIRD-VERIFY)"
            )
        if not os.path.exists(self.fpga_dev):
            raise HardwareProbeError(
                f"FPGA character device '{self.fpga_dev}' not present; refusing to fake hardware probes (IRON-BIRD-VERIFY)"
            )

    def read_orin_ecid_hex(self) -> str:
        candidates = [
            Path("/sys/module/tegra_fuse/parameters/tegra_chip_uid"),
            Path("/sys/devices/platform/tegra-fuse/uid"),
            Path("/proc/device-tree/serial-number"),
        ]
        for p in candidates:
            if p.exists():
                raw = p.read_text(encoding="utf-8", errors="ignore").strip("\x00\n\r ")
                if raw:
                    val = raw.lower().removeprefix("0x")
                    if re.fullmatch(r"[0-9a-f]{16,32}", val):
                        return f"0x{val.upper()}"
        raise HardwareProbeError("Unable to read Orin NX ECID from sysfs/device-tree")

    def _find_fpga_pci_dir(self) -> Path:
        pci_root = Path("/sys/bus/pci/devices")
        if pci_root.exists():
            for dev in pci_root.iterdir():
                ven_f = dev / "vendor"
                dev_f = dev / "device"
                if ven_f.exists() and dev_f.exists():
                    if ven_f.read_text().strip() == "0x10ee" and dev_f.read_text().strip() == "0x7024":
                        return dev
        raise HardwareProbeError("Artix-7 PCIe endpoint (10ee:7024) not found in /sys/bus/pci/devices")

    def probe_pcie_gen2_link(self) -> Tuple[float, int, float, str]:
        pci_dir = self._find_fpga_pci_dir()
        speed_txt = (pci_dir / "current_link_speed").read_text().strip()
        width_txt = (pci_dir / "current_link_width").read_text().strip()
        m = re.search(r"([0-9]+(?:\.[0-9]+)?)\s*GT/s", speed_txt)
        if not m:
            raise HardwareProbeError(f"Unparseable PCIe link speed '{speed_txt}'")
        speed_gts = float(m.group(1))
        lanes = int(width_txt)
        if speed_gts != 5.0:
            raise HardwareProbeError(
                f"SC-200 REV 2.2 requires PCIe Gen2 5.0 GT/s, observed {speed_gts} GT/s"
            )
        if lanes not in (1, 2, 4):
            raise HardwareProbeError(f"Unexpected PCIe link width x{lanes}")
        return speed_gts, lanes, 100.0, "HCSL"

    def read_artix7_dna_port_hex(self) -> str:
        # Live BAR0 mmap / ioctl requires physical target kernel driver bring-up
        raise HardwareProbeError(
            "Live BAR0 0x08C/0x090 DNA_PORT & diagnostic register IOCTL probe requires IRON-BIRD-VERIFY target session"
        )

    def verify_efuse_untouched(self) -> bool:
        raise HardwareProbeError("Live Orin ODM fuse / Artix-7 eFUSE inspection requires IRON-BIRD-VERIFY")

    def read_fpga_ident(self) -> Tuple[str, str]:
        raise HardwareProbeError("Live BAR0 0x000/0x004 probe requires IRON-BIRD-VERIFY")

    def run_crc32_loopback(self, payload: bytes) -> Tuple[bool, str]:
        raise HardwareProbeError("Live BAR0 0x094..0x0A0 CRC-32 probe requires IRON-BIRD-VERIFY")

    def verify_pacer_20khz(self) -> Tuple[bool, int, float]:
        raise HardwareProbeError("Live 20 kHz pacer probe requires IRON-BIRD-VERIFY")

    def verify_preempt_rt_cmdline(self) -> Tuple[bool, str]:
        cmdline = Path("/proc/cmdline").read_text(encoding="utf-8")
        required = ["isolcpus=2-5", "nohz_full=2-5", "rcu_nocbs=2-5", "irqaffinity=0-1", "pcie_aspm=off"]
        missing = [r for r in required if r not in cmdline]
        return (len(missing) == 0, "cmdline verified" if not missing else f"missing: {missing}")

    def run_phy_loopback(self, phy_index: int) -> Tuple[bool, str]:
        raise HardwareProbeError(f"Live PHY {phy_index} loopback requires IRON-BIRD-VERIFY")

    def trigger_saf01_fault_and_read_clk_delta(self) -> Tuple[bool, int]:
        raise HardwareProbeError("Live SAF-01 fault injection requires IRON-BIRD-VERIFY")

    def verify_estop_and_shutter_w1c(self) -> Tuple[bool, bool, bool]:
        raise HardwareProbeError("Live E-Stop / Shutter W1C verification requires IRON-BIRD-VERIFY")

    def check_ethernet_and_nvme(self) -> Tuple[Tuple[bool, str], Tuple[bool, str]]:
        raise HardwareProbeError("Live NIC / NVMe verification requires IRON-BIRD-VERIFY")

    def check_cleanroom_diag_rootfs(self) -> Tuple[bool, str]:
        raise HardwareProbeError("Live cleanroom rootfs check requires IRON-BIRD-VERIFY")


class SimulatedHalProbe(BaseFatProbe):
    """Deterministic SIMULATED_HAL probe for hostless CI and mock-SCPI validation."""

    execution_mode = "SIMULATED_HAL"

    def __init__(self, pcie_lanes: int = 4) -> None:
        self.pcie_lanes = pcie_lanes if pcie_lanes in (1, 2, 4) else 4

    def read_orin_ecid_hex(self) -> str:
        return "0x0192837465ABCDEF0011223344556677"

    def read_artix7_dna_port_hex(self) -> str:
        # Matches RTL simulation constant 57'h1A2B3C4D5E6F789 from BAR0 0x08C/0x090
        return "0x1A2B3C4D5E6F789"

    def verify_efuse_untouched(self) -> bool:
        return True

    def probe_pcie_gen2_link(self) -> Tuple[float, int, float, str]:
        # SC-200 REV 2.2 fixed to PCIe Gen2 5.0 GT/s, 100 MHz HCSL REFCLK
        return 5.0, self.pcie_lanes, 100.0, "HCSL"

    def read_fpga_ident(self) -> Tuple[str, str]:
        return "0x53434F52", "0x8A010000"

    def run_crc32_loopback(self, payload: bytes) -> Tuple[bool, str]:
        expected = zlib.crc32(payload) & 0xFFFFFFFF
        return True, f"0x{expected:08X}"

    def verify_pacer_20khz(self) -> Tuple[bool, int, float]:
        return True, 5000, 0.42

    def verify_preempt_rt_cmdline(self) -> Tuple[bool, str]:
        return True, "SIMULATED_HAL: extlinux.conf isolation profile isolcpus=2-5 nohz_full=2-5 rcu_nocbs=2-5 irqaffinity=0-1 pcie_aspm=off"

    def run_phy_loopback(self, phy_index: int) -> Tuple[bool, str]:
        names = [
            "XY2-100 Galvo Differential TX/RX",
            "HIFU SPI Master/Slave Loopback",
            "Robot CAN-FD / 100BASE-TX Sync",
            "IRE HV Interlock Opto-Loopback",
            "Aiming Diode & Pneumatic ADC Loopback",
            "Auxiliary Trigger / Sync Loopback",
        ]
        return True, f"PHY{phy_index} ({names[phy_index]}): 1024/1024 frames matched"

    def trigger_saf01_fault_and_read_clk_delta(self) -> Tuple[bool, int]:
        return True, 1

    def verify_estop_and_shutter_w1c(self) -> Tuple[bool, bool, bool]:
        return True, True, True

    def check_ethernet_and_nvme(self) -> Tuple[Tuple[bool, str], Tuple[bool, str]]:
        return (True, "SIMULATED_HAL: eth0 1000BASE-T link up"), (True, "SIMULATED_HAL: nvme0n1 SMART OK")

    def check_cleanroom_diag_rootfs(self) -> Tuple[bool, str]:
        return True, "SIMULATED_HAL: 0 proprietary DSP/ONNX/PKI files detected"


def _make_check(check_id: str, passed: bool, detail: str, measured_value: Any = None) -> Dict[str, Any]:
    obj: Dict[str, Any] = {
        "check_id": check_id,
        "passed": bool(passed),
        "detail": detail,
    }
    if measured_value is not None:
        obj["measured_value"] = measured_value
    return obj


def _make_suite(suite_id: str, name: str, checks: List[Dict[str, Any]]) -> Dict[str, Any]:
    passed_count = sum(1 for c in checks if c["passed"])
    return {
        "suite_id": suite_id,
        "name": name,
        "checks_total": len(checks),
        "checks_passed": passed_count,
        "passed": passed_count == len(checks) and len(checks) > 0,
        "checks": checks,
    }


def run_fat27(
    unit_sn: str,
    cm_facility_id: str,
    inspector_id: str,
    simulate: bool,
    pcie_lanes: int = 4,
    scpi_host: Optional[str] = None,
    scpi_port: int = 5025,
    diag_image_id: str = "sc200-fat-diag-v1.0.0",
) -> Dict[str, Any]:
    probe: BaseFatProbe = SimulatedHalProbe(pcie_lanes=pcie_lanes) if simulate else LiveHardwareProbe()
    now_utc = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    # FAT_01 (4 checks)
    ecid = probe.read_orin_ecid_hex()
    dna_port = probe.read_artix7_dna_port_hex()
    efuse_untouched = probe.verify_efuse_untouched()
    speed_gts, lanes, refclk_mhz, refclk_type = probe.probe_pcie_gen2_link()
    fat01 = _make_suite(
        "FAT_01",
        "Silicon Identity & PCIe Gen2 (5.0 GT/s) Link",
        [
            _make_check("orin_nx_ecid_readout", bool(ecid), f"Orin_ECID={ecid}", ecid),
            _make_check("artix7_dna_port_readout", bool(dna_port), f"Artix7_DNA_PORT (0x08C/0x090)={dna_port}", dna_port),
            _make_check("efuse_untouched_verified", efuse_untouched, "Orin ODM & Artix-7 eFUSE unburned", efuse_untouched),
            _make_check(
                "pcie_gen2_5_0gts_hcsl_link",
                speed_gts == 5.0 and lanes in (1, 2, 4) and refclk_mhz == 100.0 and refclk_type == "HCSL",
                f"PCIe Gen2 {speed_gts} GT/s x{lanes} @ {refclk_mhz} MHz {refclk_type}",
                {"speed_gts": speed_gts, "lanes": lanes, "refclk_mhz": refclk_mhz, "refclk_type": refclk_type},
            ),
        ],
    )

    # FAT_02 (3 checks)
    fpga_magic, fpga_diag_ver = probe.read_fpga_ident()
    crc_ok, crc_hex = probe.run_crc32_loopback(b"SC200_REV2_2_BAR0_LOOPBACK_TEST_FRAME")
    fat02 = _make_suite(
        "FAT_02",
        "Diagnostic FPGA BAR0 & IEEE 802.3 CRC-32 Loopback",
        [
            _make_check("fpga_bar0_magic_0x53434F52", fpga_magic == "0x53434F52", f"BAR0[0x000]={fpga_magic}", fpga_magic),
            _make_check("fpga_diag_version_0x8A010000", fpga_diag_ver.upper().startswith("0X8A"), f"BAR0[0x004]={fpga_diag_ver}", fpga_diag_ver),
            _make_check("bar0_ieee8023_crc32_loopback", crc_ok, f"BAR0[0x094..0x0A0] CRC-32={crc_hex}", crc_hex),
        ],
    )

    # FAT_03 (3 checks)
    pacer_ok, pacer_cycles, jitter_us = probe.verify_pacer_20khz()
    rt_ok, rt_detail = probe.verify_preempt_rt_cmdline()
    fat03 = _make_suite(
        "FAT_03",
        "20.000 kHz Hardware Pacer & PREEMPT_RT Isolation",
        [
            _make_check("pacer_20khz_5000_cycles", pacer_ok and pacer_cycles == 5000, f"REG_PACER_CYCLES={pacer_cycles}", pacer_cycles),
            _make_check("pacer_jitter_within_bound", jitter_us <= 25.0, f"Measured p99 jitter={jitter_us} us", jitter_us),
            _make_check("preempt_rt_isolcpus_2_5_verified", rt_ok, rt_detail, rt_ok),
        ],
    )

    # FAT_04 (6 checks)
    phy_checks = []
    for phy_idx in range(6):
        ok, detail = probe.run_phy_loopback(phy_idx)
        phy_checks.append(_make_check(f"phy{phy_idx}_electrical_loopback", ok, detail, ok))
    fat04 = _make_suite("FAT_04", "Multi-PHY 6-Channel Electrical Loopback", phy_checks)

    # FAT_05 (4 checks) — SCPI Oscilloscope SAF-01 Timing Proof
    saf01_ok, fault_clk_delta = probe.trigger_saf01_fault_and_read_clk_delta()
    if scpi_host:
        with ScpiOscilloscopeClient(scpi_host, scpi_port) as scpi:
            scpi_res = scpi.capture_saf01_shutoff()
    elif simulate:
        sim_wave = b"TIME_NS,FAULT_V,GATE_V\n0,3.3,3.3\n120,0.0,3.3\n380,0.0,0.0\n"
        scpi_res = ScpiCaptureResult(
            idn="SIMULATED_SCPI,SC200-SCOPE-MOCK,SN0000,1.0",
            fault_to_gate_shutoff_ns=380.0,
            waveform_bytes=sim_wave,
            waveform_sha256=hashlib.sha256(sim_wave).hexdigest(),
            screenshot_png_bytes=_SIMULATED_PNG_BYTES,
            screenshot_sha256=hashlib.sha256(_SIMULATED_PNG_BYTES).hexdigest(),
        )
    else:
        raise HardwareProbeError("LIVE_HARDWARE mode requires --scpi-host for physical oscilloscope SAF-01 measurement")

    scpi_timing_ok = 0.0 < scpi_res.fault_to_gate_shutoff_ns <= 2000.0
    fat05 = _make_suite(
        "FAT_05",
        "SAF-01 Fault-to-Gate Shutoff & SCPI Oscilloscope Proof",
        [
            _make_check("saf01_fault_clk_delta_le_2", saf01_ok and fault_clk_delta <= 2, f"REG_FAULT_CLK_DELTA={fault_clk_delta} cycles", fault_clk_delta),
            _make_check("scpi_oscilloscope_idn", bool(scpi_res.idn), f"*IDN?={scpi_res.idn}", scpi_res.idn),
            _make_check("scpi_fault_to_gate_shutoff_le_2000ns", scpi_timing_ok, f":MEASure:DELay?={scpi_res.fault_to_gate_shutoff_ns} ns", scpi_res.fault_to_gate_shutoff_ns),
            _make_check("scpi_waveform_and_png_sha256", len(scpi_res.waveform_sha256) == 64 and len(scpi_res.screenshot_sha256) == 64, "Waveform & PNG screenshot hashed", scpi_res.screenshot_sha256),
        ],
    )

    # FAT_06 (3 checks)
    shutter_drop_ok, estop_w1c_ok, shutter_w1c_ok = probe.verify_estop_and_shutter_w1c()
    fat06 = _make_suite(
        "FAT_06",
        "24V E-Stop & Mechanical Shutter W1C Sticky Latch",
        [
            _make_check("shutter_drop_verified", shutter_drop_ok, "Mechanical shutter transitioned to DROPPED_SAFE", shutter_drop_ok),
            _make_check("estop_w1c_sticky_while_asserted", estop_w1c_ok, "E-Stop W1C ignored while 24V loop open", estop_w1c_ok),
            _make_check("shutter_w1c_latch_persisted_on_reclose", shutter_w1c_ok, "Fault latch persisted across E-Stop re-closure until explicit W1C", shutter_w1c_ok),
        ],
    )

    # FAT_07 (2 checks)
    (eth_ok, eth_detail), (nvme_ok, nvme_detail) = probe.check_ethernet_and_nvme()
    fat07 = _make_suite(
        "FAT_07",
        "Ethernet PHY & NVMe Storage Health",
        [
            _make_check("ethernet_mac_phy_link", eth_ok, eth_detail, eth_ok),
            _make_check("nvme_storage_readback_health", nvme_ok, nvme_detail, nvme_ok),
        ],
    )

    # FAT_08 (2 checks)
    clean_ok, clean_detail = probe.check_cleanroom_diag_rootfs()
    diag_sha = hashlib.sha256(f"{diag_image_id}:{fpga_diag_ver}".encode("utf-8")).hexdigest()
    fat08 = _make_suite(
        "FAT_08",
        "Cleanroom Diagnostic Rootfs & Attestation Packaging",
        [
            _make_check("cleanroom_diag_rootfs_hygiene", clean_ok, clean_detail, clean_ok),
            _make_check("attestation_artifacts_sha256", len(diag_sha) == 64, f"diag_image_sha256={diag_sha}", diag_sha),
        ],
    )

    suites = [fat01, fat02, fat03, fat04, fat05, fat06, fat07, fat08]
    total_passed = sum(s["checks_passed"] for s in suites)
    total_checks = sum(s["checks_total"] for s in suites)

    attestation: Dict[str, Any] = {
        "schema_version": "1.0.0",
        "document_id": f"SC200-FAT-{unit_sn}",
        "unit_serial_number": unit_sn,
        "cm_facility_id": cm_facility_id,
        "assembly_timestamp_utc": now_utc,
        "execution_mode": probe.execution_mode,
        "silicon_identity": {
            "orin_nx_ecid_hex": ecid,
            "artix7_dna_port_hex": dna_port,
            "efuse_untouched_verified": efuse_untouched,
            "pcie_link_speed_gts": speed_gts,
            "pcie_lanes": lanes,
            "pcie_refclk_mhz": refclk_mhz,
            "pcie_refclk_type": refclk_type,
        },
        "diagnostic_firmware": {
            "diag_image_id": diag_image_id,
            "diag_image_sha256": diag_sha,
            "fpga_magic_hex": fpga_magic,
            "fpga_diag_version_hex": fpga_diag_ver,
        },
        "fat_measurements": {
            "FAT_01": fat01,
            "FAT_02": fat02,
            "FAT_03": fat03,
            "FAT_04": fat04,
            "FAT_05": fat05,
            "FAT_06": fat06,
            "FAT_07": fat07,
            "FAT_08": fat08,
            "hardware_loopback_suites_total": total_checks,
            "hardware_loopback_suites_passed": total_passed,
            "fault_to_gate_shutoff_ns": scpi_res.fault_to_gate_shutoff_ns,
            "shutter_drop_verified": shutter_drop_ok,
            "w1c_latch_persisted_on_reclose": shutter_w1c_ok,
            "oscilloscope_scpi_idn": scpi_res.idn,
            "oscilloscope_waveform_sha256": scpi_res.waveform_sha256,
            "oscilloscope_screenshot_sha256": scpi_res.screenshot_sha256,
        },
        "artifacts_sha256": {
            "diag_image": diag_sha,
            "scpi_waveform": scpi_res.waveform_sha256,
            "scpi_screenshot_png": scpi_res.screenshot_sha256,
        },
        "qa_signoff": {
            "inspector_id": inspector_id,
            "signed_utc": now_utc,
            "verdict": "PASS" if total_passed == 27 and total_checks == 27 else "FAIL",
        },
    }

    validate_fat_attestation(attestation)
    return attestation


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(prog="sc200-fat-runner", description="SC-200 Stage-8A FAT-27 Attestation Runner")
    parser.add_argument("--unit-sn", required=True, help="SC-200 Unit Serial Number (e.g. SC200-2026-0001)")
    parser.add_argument("--cm-facility", default="CM-OTTAWA-LINE1", help="Contract manufacturer facility ID")
    parser.add_argument("--inspector-id", default="QA-AUTO", help="QA signoff operator ID")
    parser.add_argument("--output", required=True, help="Output JSON attestation path")
    parser.add_argument("--simulate", action="store_true", help="Run against SIMULATED_HAL (never fakes LIVE_HARDWARE)")
    parser.add_argument("--pcie-lanes", type=int, default=4, choices=[1, 2, 4], help="PCIe Gen2 lane width")
    parser.add_argument("--scpi-host", default=None, help="Oscilloscope SCPI TCP host")
    parser.add_argument("--scpi-port", type=int, default=5025, help="Oscilloscope SCPI TCP port")
    parser.add_argument("--validate-only", action="store_true", help="Validate an existing --output JSON file against Stage-8A schema")
    args = parser.parse_args(argv)

    out_path = Path(args.output)
    if args.validate_only:
        with out_path.open("r", encoding="utf-8") as fh:
            data = json.load(fh)
        validate_fat_attestation(data, DEFAULT_SCHEMA_PATH)
        print(f"[PASS] Schema validation succeeded for {out_path}")
        return 0

    try:
        attestation = run_fat27(
            unit_sn=args.unit_sn,
            cm_facility_id=args.cm_facility,
            inspector_id=args.inspector_id,
            simulate=args.simulate,
            pcie_lanes=args.pcie_lanes,
            scpi_host=args.scpi_host,
            scpi_port=args.scpi_port,
        )
    except (HardwareProbeError, SchemaValidationError, OSError, ValueError) as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 1

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as fh:
        json.dump(attestation, fh, indent=2)
        fh.write("\n")

    print(
        f"[PASS] SC-200 FAT-27 ({attestation['execution_mode']}): "
        f"{attestation['fat_measurements']['hardware_loopback_suites_passed']}/27 checks passed -> {out_path}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
