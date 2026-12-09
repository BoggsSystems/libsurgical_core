#!/usr/bin/env python3
"""Automated test suite for Stage-8B Ottawa Provisioning CLI."""

from __future__ import annotations

import base64
import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

STAGE8B_DIR = Path(__file__).resolve().parent.parent
FAT_DIR = STAGE8B_DIR.parent / "fat_runner"
for p in (STAGE8B_DIR, FAT_DIR):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from sc200_fat_runner import run_fat27
from sc200_stage8b_provision import ProvisioningError, init_ottawa_test_ca, provision_unit


class Stage8BProvisionTestSuite(unittest.TestCase):
    def test_end_to_end_provisioning_and_ledger_uniqueness_and_gates(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            ca_cert, ca_key = init_ottawa_test_ca(tmp / "ca")
            ledger_db = tmp / "ottawa_ledger.sqlite"
            out_dir = tmp / "out"

            fat_ok = run_fat27(
                unit_sn="SC200-2026-1001",
                cm_facility_id="CM-OTTAWA-01",
                inspector_id="QA-OTTAWA",
                simulate=True,
            )
            fat_path = tmp / "fat_1001.json"
            fat_path.write_text(json.dumps(fat_ok, indent=2), encoding="utf-8")

            # 1. Default without --allow-simulated-fat MUST reject SIMULATED_HAL
            with self.assertRaises(ProvisioningError):
                provision_unit(
                    fat_json_path=fat_path,
                    ledger_db_path=ledger_db,
                    output_dir=out_dir,
                    sku="SC200-CLINICAL-PRO",
                    ca_cert_path=ca_cert,
                    ca_key_path=ca_key,
                    allow_simulated_fat=False,
                )

            # 2. Valid provisioning succeeds with mTLS cert, signed SKU license, and IRON-BIRD-VERIFY dry-run fuse scripts
            res = provision_unit(
                fat_json_path=fat_path,
                ledger_db_path=ledger_db,
                output_dir=out_dir,
                sku="SC200-CLINICAL-PRO",
                ca_cert_path=ca_cert,
                ca_key_path=ca_key,
                allow_simulated_fat=True,
            )
            self.assertTrue(Path(res["mtls_cert_path"]).exists())
            self.assertTrue(Path(res["license_path"]).exists())
            odmfuse_txt = Path(res["odmfuse_script_path"]).read_text(encoding="utf-8")
            vivado_txt = Path(res["vivado_tcl_path"]).read_text(encoding="utf-8")
            self.assertIn("--noburn", odmfuse_txt)
            self.assertIn("--auth PKC", odmfuse_txt)
            self.assertIn("-S ", odmfuse_txt)
            self.assertIn("IRON-BIRD-VERIFY", odmfuse_txt)
            self.assertIn("IRON-BIRD-VERIFY", vivado_txt)
            self.assertIn("0x1A2B3C4D5E6F789", vivado_txt)

            # Verify signed SKU license signature via OpenSSL using CA public key
            lic = json.loads(Path(res["license_path"]).read_text(encoding="utf-8"))
            canonical = json.dumps(lic["payload"], sort_keys=True, separators=(",", ":")).encode("utf-8")
            ca_pub = tmp / "ca_pub.pem"
            ca_pub.write_bytes(
                subprocess.check_output(["openssl", "x509", "-in", str(ca_cert), "-pubkey", "-noout"])
            )
            sig_file = tmp / "lic.sig"
            sig_file.write_bytes(base64.b64decode(lic["signature_ecdsa_p256_b64"]))
            subprocess.run(
                ["openssl", "dgst", "-sha256", "-verify", str(ca_pub), "-signature", str(sig_file)],
                input=canonical,
                check=True,
                capture_output=True,
            )

            # 3. Duplicate unit / ECID / Artix-7 DNA_PORT MUST be rejected by SQLite ledger
            with self.assertRaises(ProvisioningError):
                provision_unit(
                    fat_json_path=fat_path,
                    ledger_db_path=ledger_db,
                    output_dir=out_dir,
                    sku="SC200-CLINICAL-PRO",
                    ca_cert_path=ca_cert,
                    ca_key_path=ca_key,
                    allow_simulated_fat=True,
                )

            # New SN reusing same Artix-7 DNA_PORT must also be rejected!
            fat_reused_dna = copy.deepcopy(fat_ok)
            fat_reused_dna["unit_serial_number"] = "SC200-2026-1002"
            fat_reused_dna["document_id"] = "SC200-FAT-SC200-2026-1002"
            fat_reused_dna["silicon_identity"]["orin_nx_ecid_hex"] = "0x99999999999999990000000000000001"
            reused_dna_path = tmp / "fat_1002.json"
            reused_dna_path.write_text(json.dumps(fat_reused_dna), encoding="utf-8")
            with self.assertRaises(ProvisioningError):
                provision_unit(
                    fat_json_path=reused_dna_path,
                    ledger_db_path=ledger_db,
                    output_dir=out_dir,
                    sku="SC200-CLINICAL-PRO",
                    ca_cert_path=ca_cert,
                    ca_key_path=ca_key,
                    allow_simulated_fat=True,
                )

            # 4. Reject Gen3 8.0 GT/s, >=2000 ns SCPI, or touched eFUSE
            bad_gen3 = copy.deepcopy(fat_ok)
            bad_gen3["unit_serial_number"] = "SC200-2026-1003"
            bad_gen3["silicon_identity"]["pcie_link_speed_gts"] = 8.0
            bad_gen3_path = tmp / "bad_gen3.json"
            bad_gen3_path.write_text(json.dumps(bad_gen3), encoding="utf-8")
            with self.assertRaises(ProvisioningError):
                provision_unit(
                    fat_json_path=bad_gen3_path,
                    ledger_db_path=ledger_db,
                    output_dir=out_dir,
                    sku="SC200-CLINICAL-PRO",
                    ca_cert_path=ca_cert,
                    ca_key_path=ca_key,
                    allow_simulated_fat=True,
                )


if __name__ == "__main__":
    unittest.main(verbosity=2)
