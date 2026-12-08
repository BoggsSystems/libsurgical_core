"""End-to-End Verification Suite for the SurgicalCore OS v1.0 Python 3 OEM Partner SDK."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import unittest

# Ensure local `python/` package root is importable without installation
_PYTHON_ROOT = Path(__file__).resolve().parents[1]
if str(_PYTHON_ROOT) not in sys.path:
    sys.path.insert(0, str(_PYTHON_ROOT))

from surgical_core import (  # noqa: E402
    CANONICAL_PROFILES,
    SCStatus,
    SurgicalCoreAppliance,
    SurgicalCoreError,
    clear_trusted_authorities,
    pack_actuator_frame64,
    sdk_version,
    verify_actuator_frame_parity,
)


class TestPythonOemSdk(unittest.TestCase):
    def setUp(self) -> None:
        clear_trusted_authorities()

    def tearDown(self) -> None:
        clear_trusted_authorities()

    def test_sdk_version_and_even_parity_wire_frame_packing(self) -> None:
        self.assertEqual(sdk_version(), "1.0.0")

        # Verify all 6 multi-modal PHYs and single-bit corruption rejection across all 64 bit positions
        for phy_id in range(6):
            frame = pack_actuator_frame64(
                phy_id=phy_id,
                submode=phy_id & 0x07,
                gate=True,
                seq4=(phy_id * 3) & 0x0F,
                ch_a=-1250 + phy_id * 100,
                ch_b=2340 - phy_id * 50,
                ch_c=8400 + phy_id * 200,
            )
            self.assertTrue(verify_actuator_frame_parity(frame))
            self.assertEqual((frame >> 53) & 0x0F, phy_id)
            self.assertEqual((frame >> 48) & 0x01, 1)

            for bit in range(64):
                corrupted = frame ^ (1 << bit)
                self.assertFalse(
                    verify_actuator_frame_parity(corrupted),
                    f"Single-bit flip at bit {bit} must fail 64-bit even parity check",
                )

    def test_all_four_canonical_multimodal_profiles_closed_loop_and_524b_export(self) -> None:
        expected_phys = {
            "oct_laser_microablation": 0,       # XY2_100
            "ultrasound_hifu_ablation": 1,      # HIFU_SPI
            "fluorescence_robot_resection": 2,  # ROBOT_CANFD
            "ivus_ecg_pulsed_field": 4,         # IRE_HV
        }
        self.assertEqual(tuple(expected_phys.keys()), CANONICAL_PROFILES)

        for profile_id, expected_phy in expected_phys.items():
            with self.subTest(profile_id=profile_id):
                with SurgicalCoreAppliance() as app:
                    app.load_canonical_profile(profile_id)
                    app.configure_and_arm()

                    t1 = app.step_tick()
                    t2 = app.step_tick()

                    self.assertEqual(t2.primary_phy_id, expected_phy)
                    self.assertTrue(t2.actuation_gate)
                    self.assertFalse(t2.registration_veto_triggered)
                    self.assertFalse(t2.interlock_tripped)
                    self.assertTrue(t2.frame_parity_ok)
                    self.assertTrue(verify_actuator_frame_parity(t2.packed_frame64))
                    self.assertGreater(t2.loop_latency_ms, 0.0)
                    self.assertGreater(t2.onnx_inference_ms, 0.0)
                    self.assertGreater(t2.min_sdf_um, 0)
                    self.assertGreaterEqual(t2.blackbox_frames_recorded, 2)
                    self.assertGreater(t2.blackbox_frames_recorded, t1.blackbox_frames_recorded)

                    cert_raw = app.export_524b_certificate()
                    cert = json.loads(cert_raw)
                    self.assertIsInstance(cert, dict)
                    self.assertIn("BEGIN PUBLIC KEY", cert.get("device_pubkey_pem", ""))
                    body = cert.get("certificate_body", {})
                    self.assertEqual(body.get("zero_phi_invariant", {}).get("contains_phi"), False)
                    self.assertEqual(body.get("zero_phi_invariant", {}).get("frame_size_bytes"), 64)
                    self.assertGreaterEqual(body.get("total_frames_recorded", 0), 2)
                    self.assertEqual(len(cert.get("certificate_body_sha256", "")), 64)

    def test_se3_coordinate_transforms_and_invalid_matrix_rejection(self) -> None:
        with SurgicalCoreAppliance() as app:
            app.load_canonical_profile("fluorescence_robot_resection")
            app.configure_and_arm()

            base = app.step_tick()

            # Apply rigid SE(3) 90-degree Z-rotation + (+3.5, -2.0, +1.25) mm translation
            se3_rot_z90_shift = [
                [0.0, -1.0, 0.0, 3.5],
                [1.0,  0.0, 0.0, -2.0],
                [0.0,  0.0, 1.0, 1.25],
                [0.0,  0.0, 0.0, 1.0],
            ]
            app.set_world_to_actuator_se3(se3_rot_z90_shift)
            shifted = app.step_tick()

            wx, wy, wz = shifted.target_world_mm
            expected_ax = -wy + 3.5
            expected_ay = wx - 2.0
            expected_az = wz + 1.25

            self.assertAlmostEqual(shifted.target_actuator_mm[0], expected_ax, places=3)
            self.assertAlmostEqual(shifted.target_actuator_mm[1], expected_ay, places=3)
            self.assertAlmostEqual(shifted.target_actuator_mm[2], expected_az, places=3)
            self.assertGreater(
                math.dist(base.target_actuator_mm, shifted.target_actuator_mm),
                2.5,
            )

            # Non-orthogonal / scaling matrix must fail closed with SC_ERR_INVALID_SE3_TRANSFORM
            bad_scale = [
                2.0, 0.0, 0.0, 0.0,
                0.0, 2.0, 0.0, 0.0,
                0.0, 0.0, 2.0, 0.0,
                0.0, 0.0, 0.0, 1.0,
            ]
            with self.assertRaises(SurgicalCoreError) as ctx:
                app.set_world_to_actuator_se3(bad_scale)
            self.assertEqual(ctx.exception.status, SCStatus.SC_ERR_INVALID_SE3_TRANSFORM)

    def test_registration_residual_fault_veto_drops_actuation_gate(self) -> None:
        with SurgicalCoreAppliance() as app:
            app.load_canonical_profile("oct_laser_microablation")
            app.set_max_registration_error_um(60.0)
            app.configure_and_arm()

            nominal = app.step_tick()
            self.assertTrue(nominal.actuation_gate)
            self.assertFalse(nominal.registration_veto_triggered)

            # Inject 185.0 um residual (> 60.0 um ceiling) -> must veto actuation & raise SC_ERR_SAFETY_VETO
            app.inject_registration_residual_um(185.0)
            with self.assertRaises(SurgicalCoreError) as ctx:
                app.step_tick()

            err = ctx.exception
            self.assertEqual(err.status, SCStatus.SC_ERR_SAFETY_VETO)
            self.assertIsNotNone(err.telemetry)
            assert err.telemetry is not None
            self.assertTrue(err.telemetry.registration_veto_triggered)
            self.assertTrue(err.telemetry.interlock_tripped)
            self.assertFalse(err.telemetry.actuation_gate)
            self.assertEqual(err.telemetry.ch_c, 0)
            self.assertGreaterEqual(err.telemetry.registration_residual_um, 185.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
