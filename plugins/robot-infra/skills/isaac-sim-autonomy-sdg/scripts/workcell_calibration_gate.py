#!/usr/bin/env python3
"""Offline QA & safety gate for single-sheet ChArUco workcell calibration.

Python 3.10+ standard library only (zero third-party imports).

Subcommands:
  validate-cal <cal.json> [--report-md out.md]
      Validate mount types, world-camera (K, D) intrinsics, printed ruler check,
      board thickness, and Before -> After calibration health metrics. Emits a
      plain-language summary report (stdout and optional Markdown file).

  check-sweep-safety <sweep_plan.json>
      Validate that zero-motion discovery ran first, motion is explicitly
      confirmed, offline IK is 100% verified for poses + midpoints, joint margins,
      tabletop clearance, viewing tilt, joint velocity, and park_on_exit hold.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


@dataclass
class CheckResult:
    status: str  # "PASS" | "WARN" | "FAIL" | "INCONCLUSIVE"
    check: str
    detail: str


@dataclass
class GateReport:
    title: str
    results: list[CheckResult] = field(default_factory=list)
    summary_lines: list[str] = field(default_factory=list)

    def add(self, status: str, check: str, detail: str) -> None:
        self.results.append(CheckResult(status=status, check=check, detail=detail))

    @property
    def failed(self) -> bool:
        return any(r.status == "FAIL" for r in self.results)

    def format_text(self) -> str:
        lines = [f"# {self.title}", ""]
        if self.summary_lines:
            lines.append("## Summary (Before -> After)")
            lines.extend(f"- {line}" for line in self.summary_lines)
            lines.append("")
        lines.append("## Checks")
        for r in self.results:
            lines.append(f"- [{r.status}] **{r.check}**: {r.detail}")
        verdict = "FAIL" if self.failed else "PASS"
        lines.append("")
        lines.append(f"**Verdict:** {verdict}")
        return "\n".join(lines) + "\n"


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a JSON object at top level")
    return data


def _has_valid_k_d(intrinsics: Any) -> bool:
    if not isinstance(intrinsics, dict):
        return False
    k = intrinsics.get("K")
    d = intrinsics.get("D")
    k_ok = (
        isinstance(k, list)
        and len(k) == 3
        and all(isinstance(row, list) and len(row) == 3 and all(_is_number(x) for x in row) for row in k)
    )
    d_ok = isinstance(d, list) and len(d) >= 4 and all(_is_number(x) for x in d)
    return k_ok and d_ok


def validate_cal(data: dict[str, Any]) -> GateReport:
    report = GateReport(title="Workcell ChArUco Calibration Gate")

    # 1. Ruler check & board thickness
    board = data.get("board", data)
    ruler_mm = board.get("ruler_100mm_measured_mm")
    if not _is_number(ruler_mm):
        report.add("FAIL", "ruler_100mm_measured_mm", "missing or non-numeric")
    elif 95.0 <= float(ruler_mm) <= 105.0:
        report.add("PASS", "ruler_100mm_measured_mm", f"{ruler_mm:.2f} mm (within [95.0, 105.0])")
    else:
        report.add("FAIL", "ruler_100mm_measured_mm", f"{ruler_mm:.2f} mm outside [95.0, 105.0] mm")

    thickness_mm = board.get("board_thickness_mm")
    if not _is_number(thickness_mm):
        report.add("FAIL", "board_thickness_mm", "missing or non-numeric")
    elif float(thickness_mm) >= 0.0:
        report.add("PASS", "board_thickness_mm", f"{thickness_mm:.2f} mm (>= 0)")
    else:
        report.add("FAIL", "board_thickness_mm", f"{thickness_mm:.2f} mm must be >= 0")

    # 2. Cameras: mount in ("world", "link"), verified (K, D) for world cameras
    cameras = data.get("cameras", {})
    if not isinstance(cameras, dict) or not cameras:
        report.add("FAIL", "cameras", "must be a non-empty object keyed by camera name")
        return report

    for cam_name, cam in cameras.items():
        if not isinstance(cam, dict):
            report.add("FAIL", f"{cam_name}.config", "camera entry must be an object")
            continue

        mount = cam.get("mount")
        if mount not in ("world", "link"):
            report.add("FAIL", f"{cam_name}.mount", f"invalid mount={mount!r}; must be 'world' or 'link'")
        else:
            report.add("PASS", f"{cam_name}.mount", f"mount={mount}")

        if mount == "world":
            skipped = bool(cam.get("intrinsics_skipped", False))
            skip_reason = str(cam.get("intrinsics_skip_reason", "")).strip()
            verified = bool(cam.get("intrinsics_verified", False))
            intr = cam.get("intrinsics", cam)
            if skipped and skip_reason:
                report.add("WARN", f"{cam_name}.intrinsics", f"skipped with reason: {skip_reason}")
            elif verified and _has_valid_k_d(intr):
                report.add("PASS", f"{cam_name}.intrinsics", "verified (K, D) present")
            else:
                report.add(
                    "FAIL",
                    f"{cam_name}.intrinsics",
                    "world camera requires verified (K, D) intrinsics (or intrinsics_skipped=true with reason)",
                )

            # fx/fy squareness <= 2%
            k = intr.get("K") if isinstance(intr, dict) else None
            if (
                isinstance(k, list)
                and len(k) == 3
                and _is_number(k[0][0])
                and _is_number(k[1][1])
                and float(k[1][1]) != 0.0
            ):
                fx, fy = float(k[0][0]), float(k[1][1])
                ratio_err = abs(fx - fy) / max(abs(fx), abs(fy))
                if ratio_err <= 0.02:
                    report.add("PASS", f"{cam_name}.fx_fy_squareness", f"{ratio_err * 100:.2f}% (<= 2.0%)")
                else:
                    report.add("WARN", f"{cam_name}.fx_fy_squareness", f"{ratio_err * 100:.2f}% (> 2.0%)")

        # Health checks per camera
        rot_err = cam.get("robot_vs_cam_rot_err_deg")
        if _is_number(rot_err):
            if float(rot_err) <= 1.5:
                report.add("PASS", f"{cam_name}.rot_err_deg", f"{rot_err:.3f} deg (<= 1.5)")
            else:
                report.add("WARN", f"{cam_name}.rot_err_deg", f"{rot_err:.3f} deg (> 1.5 deg)")

        rmse_before = cam.get("reproj_rmse_before_px")
        rmse_after = cam.get("reproj_rmse_after_px")
        if _is_number(rmse_before) and _is_number(rmse_after):
            if float(rmse_after) <= 1.0 and float(rmse_after) <= float(rmse_before):
                report.add(
                    "PASS",
                    f"{cam_name}.reproj_rmse_px",
                    f"{rmse_before:.3f} px -> {rmse_after:.3f} px (<= 1.0 px and improved/flat)",
                )
            else:
                report.add(
                    "FAIL",
                    f"{cam_name}.reproj_rmse_px",
                    f"{rmse_before:.3f} px -> {rmse_after:.3f} px (requires after <= 1.0 px and after <= before)",
                )
            report.summary_lines.append(
                f"{cam_name}: reprojection RMSE {rmse_before:.3f} px -> {rmse_after:.3f} px"
            )
        elif _is_number(rmse_after):
            status = "PASS" if float(rmse_after) <= 1.0 else "FAIL"
            report.add(status, f"{cam_name}.reproj_rmse_px", f"after={rmse_after:.3f} px (limit <= 1.0 px)")

        lag_r = cam.get("latency_corr_r")
        lag_ms = cam.get("latency_lag_ms")
        if _is_number(lag_r):
            if float(lag_r) < 0.60:
                report.add(
                    "INCONCLUSIVE",
                    f"{cam_name}.latency_corr_r",
                    f"r={lag_r:.2f} (< 0.60; latency estimate inconclusive)",
                )
            else:
                report.add("PASS", f"{cam_name}.latency_corr_r", f"r={lag_r:.2f} (>= 0.60)")
                if _is_number(lag_ms):
                    if float(lag_ms) < -5.0:
                        report.add(
                            "WARN",
                            f"{cam_name}.latency_lag_ms",
                            f"{lag_ms:.1f} ms (< -5 ms; check timestamp clock sync)",
                        )
                    else:
                        report.add("PASS", f"{cam_name}.latency_lag_ms", f"{lag_ms:.1f} ms (>= -5 ms)")

        wireframe_mm = cam.get("wireframe_err_mm")
        if _is_number(wireframe_mm):
            if float(wireframe_mm) > 5.0:
                report.add("WARN", f"{cam_name}.wireframe_err_mm", f"{wireframe_mm:.2f} mm (> 5.0 mm)")
            else:
                report.add("PASS", f"{cam_name}.wireframe_err_mm", f"{wireframe_mm:.2f} mm (<= 5.0 mm)")

        pos_before = cam.get("pos_err_before_mm")
        pos_after = cam.get("pos_err_after_mm")
        if _is_number(pos_before) and _is_number(pos_after):
            report.summary_lines.append(
                f"{cam_name}: estimated position error {pos_before:.2f} mm -> {pos_after:.2f} mm"
            )

    if not report.summary_lines:
        report.summary_lines.append("No Before -> After error pairs provided; structural checks evaluated.")
    return report


def check_sweep_safety(data: dict[str, Any]) -> GateReport:
    report = GateReport(title="ChArUco Sweep Safety Gate")

    discover_ran = bool(data.get("zero_motion_discover_ran", False))
    report.add(
        "PASS" if discover_ran else "FAIL",
        "zero_motion_discover_ran",
        "true" if discover_ran else "must run zero-motion discover before any robot sweep",
    )

    confirm_motion = bool(data.get("confirm_motion", False))
    report.add(
        "PASS" if confirm_motion else "FAIL",
        "confirm_motion",
        "true" if confirm_motion else "explicit confirm_motion=true required",
    )

    ik_poses = bool(data.get("offline_ik_poses_verified", False))
    ik_midpoints = bool(data.get("offline_ik_midpoints_verified", False))
    if ik_poses and ik_midpoints:
        report.add("PASS", "offline_ik_verified", "100% verified for poses and midpoints")
    else:
        report.add(
            "FAIL",
            "offline_ik_verified",
            f"poses={ik_poses}, midpoints={ik_midpoints} (both must be true)",
        )

    margin = data.get("joint_limit_margin_rad")
    if _is_number(margin) and float(margin) >= 0.25:
        report.add("PASS", "joint_limit_margin_rad", f"{margin:.3f} rad (>= 0.25)")
    else:
        report.add("FAIL", "joint_limit_margin_rad", f"{margin!r} (requires >= 0.25 rad)")

    clearance = data.get("tabletop_clearance_m")
    if _is_number(clearance) and float(clearance) >= 0.16:
        report.add("PASS", "tabletop_clearance_m", f"{clearance:.3f} m (>= 0.16)")
    else:
        report.add("FAIL", "tabletop_clearance_m", f"{clearance!r} (requires >= 0.16 m)")

    tilt = data.get("viewing_tilt_deg")
    if not _is_number(tilt):
        report.add("FAIL", "viewing_tilt_deg", "missing or non-numeric")
    elif float(tilt) > 55.0:
        report.add("FAIL", "viewing_tilt_deg", f"{tilt:.1f} deg (> hard cap 55.0 deg)")
    elif float(tilt) > 48.0:
        report.add("WARN", "viewing_tilt_deg", f"{tilt:.1f} deg (> recommended 48.0, <= hard cap 55.0)")
    else:
        report.add("PASS", "viewing_tilt_deg", f"{tilt:.1f} deg (<= 48.0 deg)")

    vel = data.get("max_vel_rad_s")
    if not _is_number(vel):
        report.add("FAIL", "max_vel_rad_s", "missing or non-numeric")
    elif float(vel) > 0.80:
        report.add("FAIL", "max_vel_rad_s", f"{vel:.2f} rad/s (> hard cap 0.80 rad/s)")
    elif float(vel) > 0.50:
        report.add("WARN", "max_vel_rad_s", f"{vel:.2f} rad/s (> recommended 0.50, <= hard cap 0.80)")
    else:
        report.add("PASS", "max_vel_rad_s", f"{vel:.2f} rad/s (<= 0.50 rad/s)")

    park = bool(data.get("park_on_exit", False))
    report.add(
        "PASS" if park else "FAIL",
        "park_on_exit",
        "true" if park else "must set park_on_exit=true",
    )

    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p_val = sub.add_parser("validate-cal", help="Validate workcell calibration JSON")
    p_val.add_argument("cal_json", type=Path)
    p_val.add_argument("--report-md", type=Path, default=None)

    p_sweep = sub.add_parser("check-sweep-safety", help="Validate sweep plan safety JSON")
    p_sweep.add_argument("sweep_plan_json", type=Path)

    args = parser.parse_args(argv)

    try:
        if args.command == "validate-cal":
            report = validate_cal(_load_json(args.cal_json))
            text = report.format_text()
            if args.report_md is not None:
                args.report_md.write_text(text, encoding="utf-8")
            print(text, end="")
            return 1 if report.failed else 0

        if args.command == "check-sweep-safety":
            report = check_sweep_safety(_load_json(args.sweep_plan_json))
            print(report.format_text(), end="")
            return 1 if report.failed else 0
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
