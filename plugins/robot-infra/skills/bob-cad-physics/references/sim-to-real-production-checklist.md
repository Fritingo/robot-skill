# Production Sim-to-Real Engineering Checklist (`robot-skill` v3.7.0)

Mandatory one-shot contract for Agents authoring high-precision robotics simulations intended for production transfer.

## 1. Zero Missing Fixtures (`--require-parts`)
- Always export each fixture/workpiece in its own `.pipe` file (or pass `--scene` to `bob eval --out`).
- Validate with `bob_physics_gate.py --pipe <file> --require-parts fixture_plate,bolt_m24,nut_m24` so silent dropped parts are impossible.
- Ground every workpiece on a physical support (`workpiece_support_gap_m <= 0.5 mm`).

## 2. Actuated Multi-DOF End-Effectors (No Static U-Blocks)
- Model parallel grippers as a **wrist body + 2 independently actuated prismatic fingers** (`finger_pos` / `finger_neg`).
- Place each finger's inner contact face at `y = 0.0` in its local frame so sliding to `y = ±(gap/2)` guarantees **exact `0.000 mm` flush contact** on workpiece flats.
- Orient the approach axis and closure axis explicitly (`clamp_axis_alignment_deg <= 1.0°`); never leave a vertical jaw gap hovering around a horizontal hex head.

## 3. Sub-Millimeter Contact, Clearance & Servo Limits (`--check-kinematics`)
Every timestep `t` must pass:
- `link_detach_m < 1e-4` (continuous parent-child `FK(q)`, zero floating links)
- `clamp_jaw_gap_error_m <= 5e-4` (flush jaw contact when `clamp_grasped`)
- `clamp_center_error_m <= 1e-3` & `clamp_axis_alignment_deg <= 1.0°`
- `inter_arm_clearance_m >= 0.003` (`>= 3 mm` between opposing arm tools)
- `workpiece_support_gap_m <= 5e-4` (no floating bolt/fixture)
- `max_joint_vel_rad_s <= 3.14` & `max_joint_acc_rad_s2 <= 12.0` (real cobot servo bounds)
- Helical pitch law error `< 1e-3` & coaxial error `< 1e-3`

## 4. Production PhysX, Actuators & Domain Randomization (`--check-sim2real`)
- **PhysX TGS**: `solver_type: "TGS"`, `position_iterations >= 16`, `velocity_iterations >= 4`, `dt <= 1/240`, `enable_ccd: true`, `contact_offset <= 0.003`, `rest_offset: 0.0`.
- **Contact Materials**: `static_friction >= dynamic_friction > 0`, `0.0 <= restitution <= 0.1`.
- **Actuators & Inertials**: positive `stiffness`, `damping`, `max_effort`, `max_velocity`, `armature`; positive `mass_kg` and diagonal `ixx/iyy/izz` derived from Bob volume × real density.
- **Domain Randomization**: `pose_noise_m > 0`, `friction_scale_range` & `mass_scale_range` bracketing `1.0`.

## 5. Multi-Angle Visual QA Before Handoff
Inspect BOTH **wide 3/4 views** AND **macro close-ups** at every critical phase (approach, flush grasp, coaxial transfer, helical screwing, tightened flush). Reject any frame with floating jaws, missing fixtures, or tool-to-tool contact.

## 6. Real-Hardware SysID Calibration Checklist
- **Mass & CoM Verification**: Weigh each printed/machined link and compare against `ManipulationAssetBundle.mass_kg` (`<= 5%` delta).
- **Actuator Bench Test**: Measure idle current, stall current, and bus voltage droop under simultaneous stall; confirm match with `parts_manifest.json` (`anti_backfeed_isolated: true`).
- **Backlash & Compliance**: Log step-response overshoot, steady-state droop, and deadband per joint to update sim `stiffness`, `damping`, and `armature`.
- **Latency & Sensor Calibration**: Measure end-to-end command-to-motion latency (`ms`), encoder noise floor, and camera extrinsics reprojection error.
- **Friction & Slip Check**: Run contact/grasp pulls on real fixtures and verify base slip (`mm`) and peak wrench (`N`) stay within `codesign_eval_gate.py compare` thresholds.
