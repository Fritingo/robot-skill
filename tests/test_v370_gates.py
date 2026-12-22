"""Unit tests for robot-skill v3.7.0 gates (Python 3.10+ stdlib only, zero numpy).

Covers:
  - printable_cad_gate.py
  - codesign_eval_gate.py
  - workcell_calibration_gate.py
"""
from __future__ import annotations

import contextlib
import importlib.util
import io
import json
import os
import struct
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLUGIN = os.path.join(ROOT, "plugins", "robot-infra")
SKILLS = os.path.join(PLUGIN, "skills")


def _load(skill: str, name: str):
    path = os.path.join(SKILLS, skill, "scripts", name + ".py")
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


printable_gate = _load("bob-cad-physics", "printable_cad_gate")
codesign_gate = _load("bob-cad-physics", "codesign_eval_gate")
cal_gate = _load("isaac-sim-autonomy-sdg", "workcell_calibration_gate")


def _call_main(mod, argv: list[str]) -> tuple[int, str]:
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(io.StringIO()):
        rc = mod.main(argv)
    return rc, buf.getvalue()


def _write_binary_box_stl(path: str, sx: float, sy: float, sz: float, overhang_flare: bool = False) -> None:
    """Write a watertight binary STL box [0,sx] x [0,sy] x [0,sz] with outward normals."""
    top_x = sx * 2.5 if overhang_flare else sx
    x0, y0, z0 = 0.0, 0.0, 0.0
    x1, y1, z1 = sx, sy, sz
    v = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (top_x, y0, z1), (top_x, y1, z1), (x0, y1, z1),
    ]
    tris = [
        # bottom (z=0, normal -Z)
        (v[0], v[2], v[1]), (v[0], v[3], v[2]),
        # top (z=sz, normal +Z)
        (v[4], v[5], v[6]), (v[4], v[6], v[7]),
        # front (y=0)
        (v[0], v[1], v[5]), (v[0], v[5], v[4]),
        # back (y=sy)
        (v[2], v[3], v[7]), (v[2], v[7], v[6]),
        # left (x=0)
        (v[0], v[4], v[7]), (v[0], v[7], v[3]),
        # right (x=sx -> top_x)
        (v[1], v[2], v[6]), (v[1], v[6], v[5]),
    ]
    with open(path, "wb") as fh:
        fh.write(b"v370-test".ljust(80, b"\x00"))
        fh.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            fh.write(struct.pack("<12fH", 0.0, 0.0, 0.0, *a, *b, *c, 0))


def _write_json(path: str, data: dict) -> str:
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(data, fh)
    return path


class PrintableCadGateTests(unittest.TestCase):
    def test_valid_box_passes_and_emits_valid_bundle(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            stl = os.path.join(d, "valid_box.stl")
            bundle = os.path.join(d, "bundle.json")
            _write_binary_box_stl(stl, 20.0, 20.0, 20.0)
            rc, out = _call_main(printable_gate, [
                stl,
                "--asset-name", "valid_box",
                "--mass-kg", "0.25",
                "--strict-codesign",
                "--verify-cavity-probe-mm=50.0,10.0,10.0,5.0",
                "--emit-bundle", bundle,
            ])
            self.assertEqual(rc, 0, out)
            report = json.loads(out)
            self.assertTrue(report["passed"])
            self.assertTrue(os.path.isfile(bundle))
            rc_v, out_v = _call_main(printable_gate, ["--validate-bundle", bundle])
            self.assertEqual(rc_v, 0, out_v)

    def test_oversized_and_overhang_and_colliding_probe_fail(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            stl_big = os.path.join(d, "big_box.stl")
            _write_binary_box_stl(stl_big, 300.0, 50.0, 20.0)
            rc, out = _call_main(printable_gate, [stl_big, "--bed-mm", "220,220,220"])
            self.assertEqual(rc, 1)
            self.assertFalse(json.loads(out)["passed"])

            stl_oh = os.path.join(d, "overhang_box.stl")
            _write_binary_box_stl(stl_oh, 20.0, 20.0, 10.0, overhang_flare=True)
            rc, out = _call_main(printable_gate, [stl_oh, "--strict-codesign"])
            self.assertEqual(rc, 1)
            self.assertFalse(json.loads(out)["passed"])

            stl_ok = os.path.join(d, "probe_box.stl")
            _write_binary_box_stl(stl_ok, 20.0, 20.0, 20.0)
            rc, out = _call_main(printable_gate, [
                stl_ok,
                "--verify-cavity-probe-mm=10.0,10.0,10.0,15.0",
            ])
            self.assertEqual(rc, 1)
            self.assertFalse(json.loads(out)["passed"])

    def test_units_m_scales_meter_box_to_mm(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            stl = os.path.join(d, "meter_box.stl")
            bundle = os.path.join(d, "bundle.json")
            _write_binary_box_stl(stl, 0.08, 0.08, 0.08)
            rc, out = _call_main(printable_gate, [
                stl,
                "--units", "m",
                "--strict-codesign",
                "--asset-name", "meter_box",
                "--mass-kg", "4.35",
                "--emit-bundle", bundle,
            ])
            self.assertEqual(rc, 0, out)
            report = json.loads(out)
            self.assertTrue(report["passed"])
            self.assertAlmostEqual(report["bed_contact_area_mm2"], 6400.0, places=2)
            self.assertAlmostEqual(report["bbox_mm"]["dx"], 80.0, places=2)


class CodesignEvalGateTests(unittest.TestCase):
    def _valid_manifest(self) -> dict:
        return {
            "bus_limit_a": 10.0,
            "external_power_hub": False,
            "anti_backfeed_isolated": True,
            "structural_screw_sizes": ["M3", "M4"],
            "actuators": [
                {
                    "name": "servo_a",
                    "min_v": 6.0,
                    "max_v": 8.4,
                    "stall_current_a": 2.0,
                    "idle_current_a": 0.1,
                    "count": 4,
                    "drop_in_alternatives": ["servo_b"],
                }
            ],
        }

    def test_manifest_valid_and_failures(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            good = _write_json(os.path.join(d, "good.json"), self._valid_manifest())
            rc, out = _call_main(codesign_gate, ["validate-manifest", good])
            self.assertEqual(rc, 0, out)
            self.assertTrue(json.loads(out)["valid"])

            bad_bus = self._valid_manifest()
            bad_bus["bus_limit_a"] = 5.0
            p = _write_json(os.path.join(d, "bad_bus.json"), bad_bus)
            rc, out = _call_main(codesign_gate, ["validate-manifest", p])
            self.assertEqual(rc, 1)
            self.assertFalse(json.loads(out)["valid"])

            bad_bf = self._valid_manifest()
            bad_bf["anti_backfeed_isolated"] = False
            p = _write_json(os.path.join(d, "bad_bf.json"), bad_bf)
            rc, out = _call_main(codesign_gate, ["validate-manifest", p])
            self.assertEqual(rc, 1)
            self.assertFalse(json.loads(out)["valid"])

    def test_autopsy_four_buckets(self) -> None:
        report = {
            "schema_version": "1.0",
            "episodes": [
                {"seed": 1, "success": False, "torque_saturated": True},
                {"seed": 2, "success": False, "ik_unreachable": True},
                {"seed": 3, "success": False, "occluded": True},
                {"seed": 4, "success": False},
                {"seed": 5, "success": True},
            ],
        }
        with tempfile.TemporaryDirectory() as d:
            p = _write_json(os.path.join(d, "eval.json"), report)
            rc, out = _call_main(codesign_gate, ["autopsy", p])
            self.assertEqual(rc, 0, out)
            counts = json.loads(out)["counts"]
            self.assertEqual(counts["hardware_gap"], 1)
            self.assertEqual(counts["workspace_limit"], 1)
            self.assertEqual(counts["camera_gap"], 1)
            self.assertEqual(counts["skill_gap"], 1)

    def test_paired_crn_compare_mcnemar_adopt_vs_veto(self) -> None:
        base_eps = [{"seed": i, "success": False} for i in range(10)]
        cand_ok = [{"seed": i, "success": True, "base_slip_mm": 0.5, "peak_wrench_n": 5.0} for i in range(10)]
        cand_veto = [{"seed": i, "success": True, "base_slip_mm": 12.0, "peak_wrench_n": 5.0} for i in range(10)]
        with tempfile.TemporaryDirectory() as d:
            pb = _write_json(os.path.join(d, "base.json"), {"schema_version": "1.0", "episodes": base_eps})
            pc_ok = _write_json(os.path.join(d, "cand_ok.json"), {"schema_version": "1.0", "episodes": cand_ok})
            pc_veto = _write_json(os.path.join(d, "cand_veto.json"), {"schema_version": "1.0", "episodes": cand_veto})

            rc, out = _call_main(codesign_gate, [
                "compare", "--baseline", pb, "--candidate", pc_ok, "--max-base-slip-mm", "2.0",
            ])
            res_ok = json.loads(out)
            self.assertEqual(rc, 0, out)
            self.assertLess(res_ok["mcnemar_p_two_sided"], 0.05)
            self.assertEqual(res_ok["decision"], "ADOPT")

            rc, out = _call_main(codesign_gate, [
                "compare", "--baseline", pb, "--candidate", pc_veto, "--max-base-slip-mm", "2.0",
            ])
            res_veto = json.loads(out)
            self.assertNotEqual(res_veto["decision"], "ADOPT")


class WorkcellCalibrationGateTests(unittest.TestCase):
    def _valid_cal(self) -> dict:
        return {
            "board": {"ruler_100mm_measured_mm": 100.2, "board_thickness_mm": 3.0},
            "cameras": {
                "overhead": {
                    "mount": "world",
                    "intrinsics_verified": True,
                    "intrinsics": {
                        "K": [[600.0, 0.0, 320.0], [0.0, 601.0, 240.0], [0.0, 0.0, 1.0]],
                        "D": [0.0, 0.0, 0.0, 0.0, 0.0],
                    },
                    "rot_err_deg": 0.4,
                    "reproj_rmse_before_px": 1.8,
                    "reproj_rmse_after_px": 0.45,
                    "latency_corr_r": 0.92,
                    "latency_lag_ms": 2.0,
                    "wireframe_err_mm": 1.5,
                }
            },
        }

    def test_valid_cal_and_report_and_warnings(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            cal_p = _write_json(os.path.join(d, "cal.json"), self._valid_cal())
            rep_p = os.path.join(d, "report.md")
            rc, out = _call_main(cal_gate, ["validate-cal", cal_p, "--report-md", rep_p])
            self.assertEqual(rc, 0, out)
            self.assertTrue(os.path.isfile(rep_p))
            with open(rep_p, encoding="utf-8") as fh:
                md = fh.read()
            self.assertIn("Before -> After", md)

            warn_cal = self._valid_cal()
            warn_cal["cameras"]["overhead"]["latency_lag_ms"] = -12.0
            warn_cal["cameras"]["overhead"]["wireframe_err_mm"] = 8.5
            wp = _write_json(os.path.join(d, "warn.json"), warn_cal)
            rc, out = _call_main(cal_gate, ["validate-cal", wp])
            self.assertEqual(rc, 0, out)
            self.assertIn("[WARN]", out)

    def test_missing_world_camera_intrinsics_fails(self) -> None:
        bad = self._valid_cal()
        del bad["cameras"]["overhead"]["intrinsics"]
        with tempfile.TemporaryDirectory() as d:
            p = _write_json(os.path.join(d, "bad.json"), bad)
            rc, out = _call_main(cal_gate, ["validate-cal", p])
            self.assertEqual(rc, 1)
            self.assertIn("[FAIL]", out)

    def test_check_sweep_safety(self) -> None:
        safe = {
            "zero_motion_discover_ran": True,
            "confirm_motion": True,
            "offline_ik_poses_verified": True,
            "offline_ik_midpoints_verified": True,
            "joint_limit_margin_rad": 0.30,
            "tabletop_clearance_m": 0.20,
            "viewing_tilt_deg": 40.0,
            "max_vel_rad_s": 0.35,
            "park_on_exit": True,
        }
        with tempfile.TemporaryDirectory() as d:
            p = _write_json(os.path.join(d, "safe.json"), safe)
            rc, out = _call_main(cal_gate, ["check-sweep-safety", p])
            self.assertEqual(rc, 0, out)

            for key, bad_val in (
                ("confirm_motion", False),
                ("viewing_tilt_deg", 60.0),
                ("tabletop_clearance_m", 0.10),
            ):
                bad = dict(safe)
                bad[key] = bad_val
                bp = _write_json(os.path.join(d, f"bad_{key}.json"), bad)
                rc, out = _call_main(cal_gate, ["check-sweep-safety", bp])
                self.assertEqual(rc, 1, f"expected fail for {key}={bad_val}: {out}")


if __name__ == "__main__":
    unittest.main()
