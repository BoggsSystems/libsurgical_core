#!/usr/bin/env python3
"""
SC-200 Stage-8B Ottawa Cryptographic Provisioning CLI.

Validates Stage-8A FAT-27 attestation (27/27 checks, efuse_untouched_verified == true,
PCIe Gen2 5.0 GT/s, <2000 ns SCPI shutoff), enforces SQLite ledger uniqueness across
(unit_serial_number, orin_nx_ecid_hex, artix7_dna_port_hex), mints per-unit :8443
ECDSA P-256 mTLS certificate + signed SKU license, and emits dry-run NVIDIA odmfuse.sh
PKC/SBK + Xilinx Vivado eFUSE scripts tagged IRON-BIRD-VERIFY.
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import hashlib
import json
import sqlite3
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional

REPO_ROOT = Path(__file__).resolve().parents[2]
FAT_DIR = REPO_ROOT / "scripts" / "fat_runner"
if str(FAT_DIR) not in sys.path:
    sys.path.insert(0, str(FAT_DIR))

from schema_validator import SchemaValidationError, validate_fat_attestation


class ProvisioningError(RuntimeError):
    """Raised when Stage-8B gating, ledger uniqueness, or PKI minting fails."""


def _run_openssl(args: List[str], input_bytes: Optional[bytes] = None) -> bytes:
    proc = subprocess.run(
        ["openssl", *args],
        input=input_bytes,
        capture_output=True,
    )
    if proc.returncode != 0:
        raise ProvisioningError(
            f"openssl {' '.join(args)} failed: {proc.stderr.decode('utf-8', errors='replace').strip()}"
        )
    return proc.stdout


def init_ottawa_test_ca(ca_dir: Path) -> tuple[Path, Path]:
    """Generates a test Ottawa ECDSA P-256 Provisioning Root-CA (for offline/CI tests)."""
    ca_dir.mkdir(parents=True, exist_ok=True)
    ca_key = ca_dir / "ottawa_root_ca.key.pem"
    ca_cert = ca_dir / "ottawa_root_ca.cert.pem"
    _run_openssl(["ecparam", "-name", "prime256v1", "-genkey", "-noout", "-out", str(ca_key)])
    _run_openssl([
        "req", "-x509", "-new", "-sha256",
        "-key", str(ca_key),
        "-days", "3650",
        "-subj", "/O=Boggs Systems/OU=Ottawa Manufacturing PKI/CN=Boggs Ottawa Stage8B Test Root CA",
        "-addext", "basicConstraints=critical,CA:TRUE",
        "-addext", "keyUsage=critical,keyCertSign,cRLSign",
        "-out", str(ca_cert),
    ])
    return ca_cert, ca_key


def validate_fat_for_stage8b(
    fat_data: Dict[str, Any],
    allow_simulated_fat: bool = False,
) -> None:
    try:
        validate_fat_attestation(fat_data)
    except SchemaValidationError as exc:
        raise ProvisioningError(f"Stage-8A schema validation failed: {exc}") from exc

    exec_mode = fat_data.get("execution_mode")
    if exec_mode != "LIVE_HARDWARE" and not allow_simulated_fat:
        raise ProvisioningError(
            f"Refusing Stage-8B provisioning for execution_mode='{exec_mode}' "
            "(pass --allow-simulated-fat only for non-production software tests)"
        )

    si = fat_data["silicon_identity"]
    fm = fat_data["fat_measurements"]

    if fm["hardware_loopback_suites_passed"] != 27 or fm["hardware_loopback_suites_total"] != 27:
        raise ProvisioningError("Stage-8A requires 27/27 hardware loopback suites passed")
    if si["efuse_untouched_verified"] is not True:
        raise ProvisioningError("Stage-8A requires efuse_untouched_verified == true prior to Stage-8B")
    if float(si["pcie_link_speed_gts"]) != 5.0:
        raise ProvisioningError(f"SC-200 REV 2.2 requires PCIe Gen2 5.0 GT/s, got {si['pcie_link_speed_gts']}")
    if float(fm["fault_to_gate_shutoff_ns"]) >= 2000.0:
        raise ProvisioningError(
            f"SAF-01 SCPI shutoff must be < 2000.0 ns, got {fm['fault_to_gate_shutoff_ns']} ns"
        )
    if fm["shutter_drop_verified"] is not True or fm["w1c_latch_persisted_on_reclose"] is not True:
        raise ProvisioningError("Stage-8A requires shutter_drop_verified and w1c_latch_persisted_on_reclose")


def _init_ledger(conn: sqlite3.Connection) -> None:
    conn.execute(
        """
        CREATE TABLE IF NOT EXISTS provisioned_units (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            unit_serial_number TEXT NOT NULL UNIQUE,
            orin_nx_ecid_hex TEXT NOT NULL UNIQUE,
            artix7_dna_port_hex TEXT NOT NULL UNIQUE,
            sku TEXT NOT NULL,
            fat_document_id TEXT NOT NULL,
            mtls_cert_sha256 TEXT NOT NULL,
            license_sha256 TEXT NOT NULL,
            provisioned_utc TEXT NOT NULL,
            UNIQUE(unit_serial_number, orin_nx_ecid_hex, artix7_dna_port_hex)
        )
        """
    )
    conn.commit()


def provision_unit(
    fat_json_path: Path,
    ledger_db_path: Path,
    output_dir: Path,
    sku: str,
    ca_cert_path: Path,
    ca_key_path: Path,
    allow_simulated_fat: bool = False,
) -> Dict[str, Any]:
    with fat_json_path.open("r", encoding="utf-8") as fh:
        fat_data = json.load(fh)

    validate_fat_for_stage8b(fat_data, allow_simulated_fat=allow_simulated_fat)

    unit_sn = fat_data["unit_serial_number"]
    ecid = fat_data["silicon_identity"]["orin_nx_ecid_hex"]
    dna_port = fat_data["silicon_identity"]["artix7_dna_port_hex"]
    now_utc = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    ledger_db_path.parent.mkdir(parents=True, exist_ok=True)
    conn = sqlite3.connect(str(ledger_db_path))
    try:
        _init_ledger(conn)
        # Pre-check uniqueness before minting artifacts
        dup = conn.execute(
            """
            SELECT unit_serial_number, orin_nx_ecid_hex, artix7_dna_port_hex
            FROM provisioned_units
            WHERE unit_serial_number = ? OR orin_nx_ecid_hex = ? OR artix7_dna_port_hex = ?
            """,
            (unit_sn, ecid, dna_port),
        ).fetchone()
        if dup is not None:
            raise ProvisioningError(
                f"Duplicate silicon/unit identity rejected by Ottawa ledger: "
                f"(sn={dup[0]}, ecid={dup[1]}, dna={dup[2]})"
            )

        unit_out = output_dir / unit_sn
        unit_out.mkdir(parents=True, exist_ok=True)

        # 1. Mint per-unit :8443 ECDSA P-256 mTLS key & CA-signed certificate
        unit_key = unit_out / f"{unit_sn}_mtls_8443.key.pem"
        unit_csr = unit_out / f"{unit_sn}_mtls_8443.csr.pem"
        unit_cert = unit_out / f"{unit_sn}_mtls_8443.cert.pem"
        _run_openssl(["ecparam", "-name", "prime256v1", "-genkey", "-noout", "-out", str(unit_key)])
        unit_key.chmod(0o600)

        with tempfile.NamedTemporaryFile("w", suffix=".cnf", delete=False) as ext_f:
            ext_path = Path(ext_f.name)
            ext_f.write(
                "basicConstraints=critical,CA:FALSE\n"
                "keyUsage=critical,digitalSignature,keyEncipherment\n"
                "extendedKeyUsage=serverAuth,clientAuth\n"
                f"subjectAltName=DNS:{unit_sn}.sc200.local,DNS:localhost,IP:127.0.0.1\n"
            )
        try:
            _run_openssl([
                "req", "-new", "-sha256",
                "-key", str(unit_key),
                "-subj", f"/O=Boggs Systems/OU=SC-200 Appliance/CN={unit_sn}",
                "-out", str(unit_csr),
            ])
            _run_openssl([
                "x509", "-req", "-sha256",
                "-in", str(unit_csr),
                "-CA", str(ca_cert_path),
                "-CAkey", str(ca_key_path),
                "-CAcreateserial",
                "-days", "1825",
                "-extfile", str(ext_path),
                "-out", str(unit_cert),
            ])
            _run_openssl(["verify", "-CAfile", str(ca_cert_path), str(unit_cert)])
        finally:
            ext_path.unlink(missing_ok=True)

        cert_sha256 = hashlib.sha256(unit_cert.read_bytes()).hexdigest()

        # 2. Mint signed SKU license
        license_payload = {
            "schema_version": "1.0.0",
            "unit_serial_number": unit_sn,
            "orin_nx_ecid_hex": ecid,
            "artix7_dna_port_hex": dna_port,
            "sku": sku,
            "pcie_gen2_speed_gts": 5.0,
            "fat_document_id": fat_data["document_id"],
            "mtls_cert_sha256": cert_sha256,
            "issued_utc": now_utc,
        }
        canonical = json.dumps(license_payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
        sig_der = _run_openssl(["dgst", "-sha256", "-sign", str(ca_key_path)], input_bytes=canonical)
        signed_license = {
            "payload": license_payload,
            "payload_sha256": hashlib.sha256(canonical).hexdigest(),
            "signature_alg": "ECDSA-P256-SHA256",
            "signature_ecdsa_p256_b64": base64.b64encode(sig_der).decode("ascii"),
        }
        license_path = unit_out / f"{unit_sn}_sku_license.json"
        license_path.write_text(json.dumps(signed_license, indent=2) + "\n", encoding="utf-8")
        license_sha256 = hashlib.sha256(license_path.read_bytes()).hexdigest()

        # 3. Generate dry-run NVIDIA odmfuse.sh --noburn (PKC + SBK) & Vivado eFUSE Tcl scripts
        odmfuse_script = unit_out / f"odmfuse_{unit_sn}.sh"
        odmfuse_script.write_text(
            f"""#!/usr/bin/env bash
# IRON-BIRD-VERIFY: Stage-8B Dry-Run NVIDIA Orin NX Fuse Script (--noburn)
# Target Unit: {unit_sn} | Orin ECID: {ecid} | Artix-7 DNA: {dna_port}
set -euo pipefail
L4T_DIR="${{L4T_DIR:-/opt/nvidia/Linux_for_Tegra}}"
PKC_PEM="${{PKC_PEM:-/etc/ottawa_hsm/orin_pkc_3k.pem}}"
SBK_KEY="${{SBK_KEY:-/etc/ottawa_hsm/orin_sbk_256.key}}"

cd "$L4T_DIR"
./odmfuse.sh --noburn -i 0x23 --auth PKC -k "$PKC_PEM" -S "$SBK_KEY" jetson-orin-nano-devkit
echo "[IRON-BIRD-VERIFY] Generated fuseblob for {unit_sn} in dry-run (--noburn) mode."
""",
            encoding="utf-8",
        )
        odmfuse_script.chmod(0o755)

        vivado_tcl = unit_out / f"vivado_efuse_{unit_sn}.tcl"
        vivado_tcl.write_text(
            f"""# IRON-BIRD-VERIFY: Stage-8B Dry-Run Xilinx Artix-7 XC7A100T eFUSE Script
# Target Unit: {unit_sn} | Artix-7 DNA_PORT: {dna_port} | PCIe Gen2 5.0 GT/s
# Verify DNA_PORT matches Stage-8A attestation before Ottawa HSM eFUSE ceremony!
open_hw_manager
connect_hw_server -allow_non_jtag
open_hw_target
set dev [get_hw_devices xc7a100t_0]
current_hw_device $dev
refresh_hw_device $dev
set observed_dna [get_property REGISTER.EFUSE.FUSE_DNA $dev]
puts "Observed Artix-7 DNA=$observed_dna (Expected {dna_port})"
# IRON-BIRD-VERIFY: Dry-run only — program_hw_efuse intentionally guarded until physical ceremony:
# program_hw_efuse -aes_key_file /etc/ottawa_hsm/artix7_aes256.nky -rsa_key_hash ... $dev
close_hw_manager
""",
            encoding="utf-8",
        )

        # 4. Commit to Ottawa SQLite Ledger
        conn.execute(
            """
            INSERT INTO provisioned_units (
                unit_serial_number, orin_nx_ecid_hex, artix7_dna_port_hex,
                sku, fat_document_id, mtls_cert_sha256, license_sha256, provisioned_utc
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (unit_sn, ecid, dna_port, sku, fat_data["document_id"], cert_sha256, license_sha256, now_utc),
        )
        conn.commit()

        return {
            "unit_serial_number": unit_sn,
            "orin_nx_ecid_hex": ecid,
            "artix7_dna_port_hex": dna_port,
            "sku": sku,
            "mtls_cert_path": str(unit_cert),
            "mtls_cert_sha256": cert_sha256,
            "license_path": str(license_path),
            "odmfuse_script_path": str(odmfuse_script),
            "vivado_tcl_path": str(vivado_tcl),
        }
    finally:
        conn.close()


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="SC-200 Stage-8B Ottawa Provisioning CLI")
    parser.add_argument("--fat-json", required=True, help="Path to Stage-8A FAT-27 attestation JSON")
    parser.add_argument("--ledger-db", required=True, help="Path to Ottawa SQLite uniqueness ledger")
    parser.add_argument("--output-dir", required=True, help="Output directory for unit cert, license, and fuse scripts")
    parser.add_argument("--sku", default="SC200-PRO-CLINICAL", help="Clinical SKU identifier")
    parser.add_argument("--ca-cert", default=None, help="Ottawa Provisioning CA certificate PEM")
    parser.add_argument("--ca-key", default=None, help="Ottawa Provisioning CA private key PEM")
    parser.add_argument("--init-test-ca", action="store_true", help="Create ephemeral test Ottawa CA in output-dir/_test_ca")
    parser.add_argument("--allow-simulated-fat", action="store_true", help="Permit SIMULATED_HAL FAT JSON for software CI tests")
    args = parser.parse_args(argv)

    out_dir = Path(args.output_dir)
    if args.init_test_ca:
        ca_cert, ca_key = init_ottawa_test_ca(out_dir / "_test_ca")
    else:
        if not args.ca_cert or not args.ca_key:
            print("[FAIL] --ca-cert and --ca-key are required unless --init-test-ca is set", file=sys.stderr)
            return 2
        ca_cert, ca_key = Path(args.ca_cert), Path(args.ca_key)

    try:
        res = provision_unit(
            fat_json_path=Path(args.fat_json),
            ledger_db_path=Path(args.ledger_db),
            output_dir=out_dir,
            sku=args.sku,
            ca_cert_path=ca_cert,
            ca_key_path=ca_key,
            allow_simulated_fat=args.allow_simulated_fat,
        )
    except (ProvisioningError, sqlite3.IntegrityError, OSError, ValueError) as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 1

    print(f"[PASS] Provisioned {res['unit_serial_number']} (SKU={res['sku']}) -> {out_dir / res['unit_serial_number']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
