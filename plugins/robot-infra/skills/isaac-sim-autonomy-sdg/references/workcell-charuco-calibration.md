# Single-Sheet ChArUco Workcell Calibration

Run a repeatable, safety-gated hand-eye and world-camera calibration using a single printed ChArUco sheet.

## 1. Exact-Scale Board Preparation
- Print the ChArUco sheet at **100% / Actual Size** (never "Fit to Page").
- Measure the printed `100.0 mm` ruler bar with calipers; accept only `[95.0, 105.0] mm`.
- Mount on a **rigid flat backing** (aluminum plate, acrylic, or foam-core) and record `board_thickness_mm >= 0`.

## 2. Four-Stage Calibration Flow

1. **Zero-Motion `discover`**: Enumerate cameras, verify ROS 2 topics, TF frames, and `mount` (`"world"` or `"link"` only). No robot motion occurs.
2. **World-Only `wave-calibrate`**: Keep the robot still or wave only the board in front of `"world"` cameras to verify/solve intrinsics `(K, D)` and check `fx/fy` squareness (`<= 2%`). Skip only with an explicit reason.
3. **Safety-Gated `sweep-capture`**: Run the offline safety gate before moving the arm:
   - `zero_motion_discover_ran: true` and `confirm_motion: true`
   - Offline IK 100% verified for both target poses and midpoints
   - `joint_limit_margin_rad >= 0.25`, `tabletop_clearance_m >= 0.16`
   - `viewing_tilt_deg <= 48` (hard cap `55`), `max_vel_rad_s <= 0.50` (hard cap `0.80`)
   - `park_on_exit: true`
4. **Offline Solve + QA**: Solve extrinsics into `.robot_calibration.json`, run `workcell_calibration_gate.py validate-cal`, and visually inspect `overlay_<cam>.png`.

## 3. QA Thresholds & Plain-Language Report
| Check | Target | On Exceedance |
| :--- | :--- | :--- |
| `ruler_100mm_measured_mm` | `[95.0, 105.0] mm` | `FAIL` |
| `board_thickness_mm` | `>= 0` | `FAIL` |
| `mount` | `"world"` or `"link"` | `FAIL` |
| World camera `(K, D)` | Verified (or skipped w/ reason) | `FAIL` |
| `fx/fy` squareness | `<= 2%` | `WARN` |
| Robot-vs-cam rotation error | `<= 1.5 deg` | `WARN` |
| Reprojection RMSE | `<= 1.0 px` and `after <= before` | `FAIL` |
| Latency correlation `r` | `>= 0.60` | `INCONCLUSIVE` |
| Latency lag | `>= -5 ms` | `WARN` |
| Wireframe overlay error | `<= 5 mm` | `WARN` |

Store outputs under `~/isaac_outputs/calibration/` and attach both the Before -> After Markdown report and `overlay_<cam>.png` before signing off.
