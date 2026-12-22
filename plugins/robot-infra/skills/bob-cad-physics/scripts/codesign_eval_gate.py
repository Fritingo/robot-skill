#!/usr/bin/env python3
"""Hardware Co-Design Electrical Manifest, Eval Report, Autopsy & Paired CRN Gate.

Python 3.10+ standard library only (zero third-party imports).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

REQUIRED_ACTUATOR_FIELDS = (
    "min_v",
    "max_v",
    "stall_current_a",
    "idle_current_a",
    "count",
    "drop_in_alternatives",
)
REQUIRED_REPORT_FIELDS = ("schema_version", "episodes")


def exact_mcnemar_two_sided_p(b: int, c: int) -> float:
    """Exact two-sided binomial McNemar p-value for discordant counts b and c."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    # Two-sided probability: 2 * sum_{i=0..k} C(n, i) * 0.5^n, capped at 1.0
    cdf = sum(math.comb(n, i) for i in range(k + 1)) * (0.5**n)
    return min(1.0, 2.0 * cdf)


def cmd_validate_manifest(path: Path) -> int:
    data = json.loads(path.read_text(encoding="utf-8"))
    errors: list[str] = []

    actuators = data.get("actuators")
    if not isinstance(actuators, list) or not actuators:
        errors.append("actuators must be a non-empty list")
        actuators = []

    total_stall_a = 0.0
    for idx, act in enumerate(actuators):
        for field in REQUIRED_ACTUATOR_FIELDS:
            if field not in act:
                errors.append(f"actuator[{idx}] missing field: {field}")
        stall = act.get("stall_current_a", 0.0)
        count = act.get("count", 0)
        if isinstance(stall, (int, float)) and isinstance(count, int):
            total_stall_a += stall * count

    bus_limit_a = data.get("bus_limit_a")
    external_hub = bool(data.get("external_power_hub", False))
    if isinstance(bus_limit_a, (int, float)) and not external_hub and total_stall_a > bus_limit_a:
        errors.append(
            f"Simultaneous stall current {total_stall_a:.2f} A exceeds bus_limit_a {bus_limit_a:.2f} A "
            "(set external_power_hub=true if powered externally)"
        )

    if data.get("anti_backfeed_isolated") is not True:
        errors.append("anti_backfeed_isolated must be true")

    screw_sizes = data.get("structural_screw_sizes", [])
    if not isinstance(screw_sizes, list) or len(screw_sizes) > 2:
        errors.append(f"structural_screw_sizes must have <= 2 entries, got {len(screw_sizes) if isinstance(screw_sizes, list) else 'invalid'}")

    result = {
        "manifest": str(path),
        "total_stall_current_a": round(total_stall_a, 4),
        "external_power_hub": external_hub,
        "valid": len(errors) == 0,
        "errors": errors,
    }
    print(json.dumps(result, indent=2))
    return 0 if not errors else 1


def _validate_report_dict(data: dict[str, Any]) -> list[str]:
    errors: list[str] = []
    for field in REQUIRED_REPORT_FIELDS:
        if field not in data:
            errors.append(f"Missing required field: {field}")
    if data.get("schema_version") != "1.0":
        errors.append("schema_version must be '1.0'")
    episodes = data.get("episodes")
    if not isinstance(episodes, list) or not episodes:
        errors.append("episodes must be a non-empty list")
        return errors
    for idx, ep in enumerate(episodes):
        if "seed" not in ep:
            errors.append(f"episode[{idx}] missing seed")
        if "success" not in ep or not isinstance(ep["success"], bool):
            errors.append(f"episode[{idx}] missing boolean success")
    return errors


def cmd_validate_report(path: Path) -> int:
    data = json.loads(path.read_text(encoding="utf-8"))
    errors = _validate_report_dict(data)
    print(json.dumps({"report": str(path), "valid": len(errors) == 0, "errors": errors}, indent=2))
    return 0 if not errors else 1


def classify_episode(ep: dict[str, Any], max_wrench_n: float | None, max_base_slip_mm: float | None) -> str | None:
    """Classify a failing or violating episode into one of four root-cause buckets."""
    wrench_exceeded = (
        max_wrench_n is not None and isinstance(ep.get("peak_wrench_n"), (int, float)) and ep["peak_wrench_n"] > max_wrench_n
    )
    slip_exceeded = (
        max_base_slip_mm is not None
        and isinstance(ep.get("base_slip_mm"), (int, float))
        and ep["base_slip_mm"] > max_base_slip_mm
    )
    if ep.get("safety_veto") or ep.get("torque_saturated") or wrench_exceeded or slip_exceeded:
        return "hardware_gap"
    if ep.get("ik_unreachable") or ep.get("workspace_limit"):
        return "workspace_limit"
    if ep.get("blind_drop") or ep.get("occluded") or ep.get("camera_gap"):
        return "camera_gap"
    if not ep.get("success", False):
        return "skill_gap"
    return None


def cmd_autopsy(path: Path, max_wrench_n: float | None, max_base_slip_mm: float | None) -> int:
    data = json.loads(path.read_text(encoding="utf-8"))
    counts = {"hardware_gap": 0, "workspace_limit": 0, "camera_gap": 0, "skill_gap": 0}
    classified: list[dict[str, Any]] = []
    for ep in data.get("episodes", []):
        bucket = classify_episode(ep, max_wrench_n, max_base_slip_mm)
        if bucket is not None:
            counts[bucket] += 1
            classified.append({"seed": ep.get("seed"), "bucket": bucket})
    print(
        json.dumps(
            {
                "report": str(path),
                "total_episodes": len(data.get("episodes", [])),
                "counts": counts,
                "classified": classified,
            },
            indent=2,
        )
    )
    return 0


def cmd_compare(
    baseline_path: Path,
    candidate_path: Path,
    max_wrench_n: float | None,
    max_base_slip_mm: float | None,
) -> int:
    base = json.loads(baseline_path.read_text(encoding="utf-8"))
    cand = json.loads(candidate_path.read_text(encoding="utf-8"))

    base_eps = {ep["seed"]: ep for ep in base.get("episodes", [])}
    cand_eps = {ep["seed"]: ep for ep in cand.get("episodes", [])}
    if set(base_eps.keys()) != set(cand_eps.keys()):
        print(
            json.dumps(
                {"decision": "REJECT", "reason": "Seed sets do not match for paired CRN comparison"},
                indent=2,
            )
        )
        return 1

    b = 0  # baseline pass, candidate fail
    c = 0  # baseline fail, candidate pass
    safety_vetoes = 0
    blind_drops = 0
    hardware_gaps = 0
    for seed in sorted(base_eps.keys()):
        bp = bool(base_eps[seed].get("success", False))
        cp_ep = cand_eps[seed]
        cp = bool(cp_ep.get("success", False))
        if bp and not cp:
            b += 1
        elif not bp and cp:
            c += 1
        if cp_ep.get("safety_veto"):
            safety_vetoes += 1
        if cp_ep.get("blind_drop"):
            blind_drops += 1
        if classify_episode(cp_ep, max_wrench_n, max_base_slip_mm) == "hardware_gap":
            hardware_gaps += 1

    p_val = exact_mcnemar_two_sided_p(b, c)
    base_rate = sum(1 for ep in base_eps.values() if ep.get("success")) / len(base_eps)
    cand_rate = sum(1 for ep in cand_eps.values() if ep.get("success")) / len(cand_eps)

    reasons: list[str] = []
    if cand_rate <= base_rate:
        reasons.append(f"candidate success rate {cand_rate:.3f} <= baseline {base_rate:.3f}")
    if p_val >= 0.05:
        reasons.append(f"McNemar two-sided p={p_val:.4f} >= 0.05")
    if safety_vetoes > 0:
        reasons.append(f"safety_vetoes={safety_vetoes} > 0")
    if blind_drops > 0:
        reasons.append(f"blind_drops={blind_drops} > 0")
    if hardware_gaps > 0:
        reasons.append(f"hardware_gaps={hardware_gaps} > 0 (cannot bypass hardware_gap with ADOPT)")

    decision = "ADOPT" if not reasons else "REJECT"
    print(
        json.dumps(
            {
                "decision": decision,
                "n_seeds": len(base_eps),
                "baseline_success_rate": round(base_rate, 4),
                "candidate_success_rate": round(cand_rate, 4),
                "discordant_base_only_b": b,
                "discordant_cand_only_c": c,
                "mcnemar_p_two_sided": round(p_val, 6),
                "safety_vetoes": safety_vetoes,
                "blind_drops": blind_drops,
                "hardware_gaps": hardware_gaps,
                "reasons": reasons,
            },
            indent=2,
        )
    )
    return 0 if decision == "ADOPT" else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Hardware Co-Design Evaluation Gate")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_man = sub.add_parser("validate-manifest", help="Gate 0 electrical & BOM manifest check")
    p_man.add_argument("manifest", type=Path)

    p_val = sub.add_parser("validate", help="Validate EmbodiedEvalReport schema v1.0")
    p_val.add_argument("report", type=Path)

    p_aut = sub.add_parser("autopsy", help="Classify failing/violating episodes")
    p_aut.add_argument("report", type=Path)
    p_aut.add_argument("--max-wrench-n", type=float, default=None)
    p_aut.add_argument("--max-base-slip-mm", type=float, default=None)

    p_cmp = sub.add_parser("compare", help="Paired CRN comparison with McNemar exact test")
    p_cmp.add_argument("--baseline", type=Path, required=True)
    p_cmp.add_argument("--candidate", type=Path, required=True)
    p_cmp.add_argument("--max-wrench-n", type=float, default=None)
    p_cmp.add_argument("--max-base-slip-mm", type=float, default=None)

    args = parser.parse_args(argv)
    if args.cmd == "validate-manifest":
        return cmd_validate_manifest(args.manifest)
    if args.cmd == "validate":
        return cmd_validate_report(args.report)
    if args.cmd == "autopsy":
        return cmd_autopsy(args.report, args.max_wrench_n, args.max_base_slip_mm)
    if args.cmd == "compare":
        return cmd_compare(args.baseline, args.candidate, args.max_wrench_n, args.max_base_slip_mm)
    return 1


if __name__ == "__main__":
    sys.exit(main())
