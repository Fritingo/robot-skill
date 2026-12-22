#!/usr/bin/env python3
"""Unit tests for v3.7.0 bob-cad-physics one-shot toolchain scripts."""
from __future__ import annotations

import struct
import sys
import tempfile
import unittest
from pathlib import Path

try:
    import numpy as np  # noqa: F401
    HAS_NUMPY = True
except ImportError:
    HAS_NUMPY = False

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPTS_DIR = REPO_ROOT / "plugins" / "robot-infra" / "skills" / "bob-cad-physics" / "scripts"
EXAMPLES_DIR = REPO_ROOT / "plugins" / "robot-infra" / "skills" / "bob-cad-physics" / "examples"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from bob_physics_gate import validate_kinematics
if HAS_NUMPY:
    from gate2_kinematics_inertia import analytic_dh_fk, audit_urdf_inertials, urdf_fk
    from mesh_inertia import (
        audit_mesh_topology,
        combine_inertial_with_components,
        compute_exact_mesh_inertia,
        load_stl_triangles,
        validate_inertia_tensor,
    )
    from sim2real_hooks import (
        CameraCalibrationPerturber,
        ControlLatencyBuffer,
        DynamicsDomainRandomizer,
        EncoderNoiseInjector,
    )
from isaac_scene_common import (
    extract_validated_drive_params,
    point_to_aabb_clearance_mm,
    resolve_station_indices,
)


def _write_box_binary_stl(path: Path, sx: float, sy: float, sz: float) -> None:
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    v = [
        (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
        (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
    ]
    faces = [
        (0, 2, 1), (0, 3, 2),  # -Z
        (4, 5, 6), (4, 6, 7),  # +Z
        (0, 1, 5), (0, 5, 4),  # -Y
        (2, 3, 7), (2, 7, 6),  # +Y
        (0, 4, 7), (0, 7, 3),  # -X
        (1, 2, 6), (1, 6, 5),  # +X
    ]
    buf = bytearray(b"unit test box" + b" " * (80 - 13))
    buf += struct.pack("<I", len(faces))
    for i0, i1, i2 in faces:
        buf += struct.pack("<3f", 0.0, 0.0, 0.0)
        for idx in (i0, i1, i2):
            buf += struct.pack("<3f", *v[idx])
        buf += struct.pack("<H", 0)
    path.write_bytes(bytes(buf))


class TestMeshInertiaAndPipeline(unittest.TestCase):
    @unittest.skipUnless(HAS_NUMPY, "numpy not installed on host")
    def test_exact_box_topology_and_analytic_inertia(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            stl_path = Path(td) / "box.stl"
            _write_box_binary_stl(stl_path, 0.2, 0.4, 0.6)
            tris = load_stl_triangles(stl_path)
            topo = audit_mesh_topology(tris)
            self.assertTrue(topo["watertight"])
            self.assertEqual(topo["boundary_edges"], 0)
            self.assertEqual(topo["non_manifold_edges"], 0)
            self.assertEqual(topo["shell_count"], 1)

            rho = 2700.0
            ine = compute_exact_mesh_inertia(tris, rho)
            exp_vol = 0.2 * 0.4 * 0.6
            exp_mass = rho * exp_vol
            self.assertAlmostEqual(ine["volume_m3"], exp_vol, places=6)
            self.assertAlmostEqual(ine["mass_kg"], exp_mass, places=4)
            self.assertAlmostEqual(ine["ixx"], exp_mass * (0.4**2 + 0.6**2) / 12.0, places=5)
            self.assertAlmostEqual(ine["iyy"], exp_mass * (0.2**2 + 0.6**2) / 12.0, places=5)
            self.assertAlmostEqual(ine["izz"], exp_mass * (0.2**2 + 0.4**2) / 12.0, places=5)
            self.assertEqual(validate_inertia_tensor(ine["mass_kg"], ine["inertia_3x3"]), [])

    @unittest.skipUnless(HAS_NUMPY, "numpy not installed on host")
    def test_combine_concentrated_mass_and_invalid_tensor(self) -> None:
        base = {
            "mass_kg": 1.0,
            "com_m": [0.0, 0.0, 0.0],
            "inertia_3x3": [[0.01, 0.0, 0.0], [0.0, 0.02, 0.0], [0.0, 0.0, 0.025]],
        }
        comb = combine_inertial_with_components(
            base,
            [{"name": "motor", "mass_kg": 2.0, "com_m": [0.0, 0.0, 0.1], "shape": "cylinder", "dims": [0.04, 0.06]}],
        )
        self.assertAlmostEqual(comb["mass_kg"], 3.0, places=6)
        self.assertGreater(comb["com_m"][2], 0.05)
        self.assertGreater(comb["ixx"], base["inertia_3x3"][0][0])

        # Non-positive-definite & triangle inequality rejection
        self.assertTrue(validate_inertia_tensor(1.0, [[-0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]))
        self.assertTrue(validate_inertia_tensor(1.0, [[0.01, 0, 0], [0, 0.01, 0], [0, 0, 0.1]]))

    @unittest.skipUnless(HAS_NUMPY, "numpy not installed on host")
    def test_sim2real_hooks(self) -> None:
        buf = ControlLatencyBuffer(delay_steps=2)
        self.assertEqual(buf.push([1.0])[0], 1.0)
        self.assertEqual(buf.push([2.0])[0], 1.0)
        self.assertEqual(buf.push([3.0])[0], 1.0)
        self.assertEqual(buf.push([4.0])[0], 2.0)

        enc = EncoderNoiseInjector(std_rad=0.0001, quantization_bits=16, seed=1)
        q = enc.apply([0.0, 0.5])
        self.assertEqual(q.shape, (2,))

        cam = CameraCalibrationPerturber(seed=1).sample()
        self.assertEqual(len(cam["pos_offset_m"]), 3)
        dr = DynamicsDomainRandomizer(seed=1).sample(num_links=6)
        self.assertEqual(len(dr["mass_scale"]), 6)

    def test_capsule_collision_gate(self) -> None:
        colliding = {
            "timesteps": [
                {
                    "t": 0.0,
                    "left_capsules": [{"name": "L", "p0": [0, 0, 0], "p1": [0, 0, 0.2], "radius": 0.05}],
                    "right_capsules": [{"name": "R", "p0": [0.06, 0, 0.1], "p1": [0.2, 0, 0.1], "radius": 0.05}],
                }
            ]
        }
        self.assertTrue(validate_kinematics(colliding))
        clear = {
            "timesteps": [
                {
                    "t": 0.0,
                    "left_capsules": [{"name": "L", "p0": [0, 0, 0], "p1": [0, 0, 0.2], "radius": 0.05}],
                    "right_capsules": [{"name": "R", "p0": [0.2, 0, 0.1], "p1": [0.4, 0, 0.1], "radius": 0.05}],
                }
            ]
        }
        self.assertEqual(validate_kinematics(clear), [])

    @unittest.skipUnless(HAS_NUMPY, "numpy not installed on host")
    def test_dh_fk_matches_bob_arm6_spec(self) -> None:
        import yaml

        spec = yaml.safe_load((EXAMPLES_DIR / "bob_arm6_spec.yaml").read_text(encoding="utf-8"))
        self.assertEqual(len(spec["dh_params"]), 6)
        self.assertGreaterEqual(len(spec["fk_test_configs"]), 12)
        t_dh = analytic_dh_fk(spec["dh_params"], [0.0] * 6)
        self.assertAlmostEqual(float(t_dh[2, 3]), 1.20, places=5)

    @unittest.skipUnless(HAS_NUMPY, "numpy not installed on host")
    def test_placeholder_inertia_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad.urdf"
            p.write_text(
                '<robot name="bad"><link name="l1"><inertial>'
                '<mass value="1.0"/>'
                '<inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>'
                "</inertial></link></robot>",
                encoding="utf-8",
            )
            errs = audit_urdf_inertials(p)
            self.assertTrue(any("placeholder" in e for e in errs))


    def test_resolve_station_indices_and_spec(self) -> None:
        self.assertEqual(resolve_station_indices({"gate4_joint_targets": [[0], [1], [2], [3]]}), [0, 2, 3])
        self.assertEqual(
            resolve_station_indices(
                {"gate4_joint_targets": [[0], [1]], "gate4_station_indices": [0, 1, 5, -1]}
            ),
            [0, 1],
        )

    def test_drive_param_validation_rejects_infinite_kp_or_zero_armature(self) -> None:
        import yaml

        spec = yaml.safe_load((EXAMPLES_DIR / "bob_arm6_spec.yaml").read_text(encoding="utf-8"))
        actuated, kps, kds, armatures, efforts = extract_validated_drive_params(spec)
        self.assertEqual(len(actuated), 6)
        self.assertTrue(all(0.0 < kp <= 1e5 for kp in kps))
        self.assertTrue(all(kd >= 0.0 for kd in kds))
        self.assertTrue(all(a > 0.0 for a in armatures))
        self.assertTrue(all(e > 0.0 for e in efforts))

        with self.assertRaises(ValueError):
            extract_validated_drive_params({"joints": [{"name": "j1", "type": "revolute", "kp": 1e7, "armature": 0.05}]})
        with self.assertRaises(ValueError):
            extract_validated_drive_params({"joints": [{"name": "j1", "type": "revolute", "kp": 1000.0, "armature": 0.0}]})


    def test_point_to_aabb_clearance_mm(self) -> None:
        # Box centered at (0,0,0), size (0.10, 0.20, 0.40) -> half (0.05, 0.10, 0.20)
        self.assertAlmostEqual(point_to_aabb_clearance_mm((0.0, 0.0, 0.0), (0, 0, 0), (0.1, 0.2, 0.4)), 0.0)
        self.assertAlmostEqual(point_to_aabb_clearance_mm((0.08, 0.0, 0.0), (0, 0, 0), (0.1, 0.2, 0.4)), 30.0, places=5)
        self.assertAlmostEqual(point_to_aabb_clearance_mm((0.08, 0.14, 0.20), (0, 0, 0), (0.1, 0.2, 0.4)), 50.0, places=5)


if __name__ == "__main__":
    unittest.main()
