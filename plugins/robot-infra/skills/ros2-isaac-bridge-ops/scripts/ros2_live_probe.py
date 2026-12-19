#!/usr/bin/env python3
"""Bounded ROS 2 Jazzy probes and a guarded motion helper. Prints JSON.

Every subprocess has a hard timeout (--timeout, default 5 s) so a probe can never hang. Python 3.10+
standard library only; requires the `ros2` CLI on PATH (source /opt/ros/jazzy/setup.bash first).

Subcommands: snapshot, clock-check, qos-check, echo, tf-check, stop, safe-move.
`stop` and `safe-move` publish geometry_msgs/msg/Twist; use --dry-run to print the commands only.
`safe-move` refuses while a ros-bridge to an external peer is active unless --allow-bridged-actuation.
Publishing a zero Twist is not proof that an actuator stopped; verify with odometry.

Exit codes: 0 ok, 1 check failed or refused, 2 invalid arguments.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time

MAX_DURATION_S = 10.0
ZERO_TWIST = "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
RUN_ENV_KEYS = ["ROS_DISTRO", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION",
                "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_FASTDDS_PROFILE",
                "FASTRTPS_DEFAULT_PROFILES_FILE",
                "FASTDDS_DEFAULT_PROFILES_FILE", "DOCKER_HOST", "AMENT_PREFIX_PATH"]


def run_cmd(cmd: list[str], timeout: float) -> tuple[int, str, bool]:
    """Run a command with a hard timeout. Returns (returncode, combined output, timed_out)."""
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    except OSError as exc:
        return 127, str(exc), False
    try:
        out, _ = proc.communicate(timeout=timeout)
        return proc.returncode, out or "", False
    except subprocess.TimeoutExpired:
        proc.kill()
        out, _ = proc.communicate()
        return 124, out or "", True


# ------------------------------------------------------------------------------ parsing helpers
def parse_clock(text: str) -> float | None:
    sec = re.search(r"\bsec:\s*(-?\d+)", text)
    nsec = re.search(r"\bnanosec:\s*(\d+)", text)
    if not sec:
        return None
    return int(sec.group(1)) + (int(nsec.group(1)) / 1e9 if nsec else 0.0)


def analyze_qos_info(text: str) -> dict:
    """Parse `ros2 topic info -v` output and report FastDDS/DDS-relevant incompatibilities."""
    pubs: list[dict] = []
    subs: list[dict] = []
    section = None
    cur: dict | None = None
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("Publisher count"):
            section = pubs
        elif s.startswith("Subscription count"):
            section = subs
        elif s.startswith("Node name:") and section is not None:
            cur = {"node": s.split(":", 1)[1].strip(), "reliability": None, "durability": None}
            section.append(cur)
        elif cur is not None and s.startswith("Reliability:"):
            cur["reliability"] = s.split(":", 1)[1].strip()
        elif cur is not None and s.startswith("Durability:"):
            cur["durability"] = s.split(":", 1)[1].strip()
    issues: list[dict] = []
    for p in pubs:
        for q in subs:
            if p["reliability"] == "BEST_EFFORT" and q["reliability"] == "RELIABLE":
                issues.append({"severity": "error", "code": "qos-incompatible",
                               "message": f"publisher {p['node']} is BEST_EFFORT but subscriber {q['node']} is RELIABLE: no data flows."})
            if p["durability"] == "VOLATILE" and q["durability"] == "TRANSIENT_LOCAL":
                issues.append({"severity": "error", "code": "qos-incompatible",
                               "message": f"publisher {p['node']} is VOLATILE but subscriber {q['node']} is TRANSIENT_LOCAL."})
            if p["durability"] == "TRANSIENT_LOCAL" and q["durability"] == "VOLATILE":
                issues.append({"severity": "warn", "code": "qos-late-joiner",
                               "message": f"subscriber {q['node']} is VOLATILE and will not receive the retained sample from {p['node']}."})
    if not pubs:
        issues.append({"severity": "warn", "code": "no-publisher", "message": "no publisher on this topic."})
    if not subs:
        issues.append({"severity": "warn", "code": "no-subscriber", "message": "no subscriber on this topic."})
    return {"publishers": pubs, "subscribers": subs, "issues": issues,
            "compatible": not any(i["severity"] == "error" for i in issues)}


def pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    if os.name == "nt":
        import ctypes
        handle = ctypes.windll.kernel32.OpenProcess(0x1000, False, pid)  # PROCESS_QUERY_LIMITED_INFORMATION
        if handle:
            ctypes.windll.kernel32.CloseHandle(handle)
            return True
        return False
    try:
        os.kill(pid, 0)
        return True
    except PermissionError:
        return True
    except OSError:
        return False


def bridge_state(state_dir: str | None = None) -> dict:
    user = os.environ.get("USER") or os.environ.get("USERNAME") or "dev"
    state_dir = state_dir or os.environ.get("STATE_DIR") or f"/tmp/ros-bridge-{user}"
    meta: dict = {}
    try:
        with open(os.path.join(state_dir, "meta.env"), encoding="utf-8") as fh:
            for ln in fh:
                if "=" in ln:
                    k, v = ln.strip().split("=", 1)
                    meta[k] = v
    except OSError:
        pass
    alive = False
    try:
        with open(os.path.join(state_dir, "bridge.pid"), encoding="utf-8") as fh:
            alive = pid_alive(int(fh.read().strip() or 0))
    except (OSError, ValueError):
        pass
    mode = meta.get("MODE")
    return {"state_dir": state_dir, "mode": mode, "running": alive, "target": meta.get("TARGET"),
            "allow": meta.get("ALLOW"), "external_peer_active": bool(alive and mode in ("connect", "hub")),
            "serving": bool(alive and mode == "serve")}


def clamp(value: float, limit: float) -> tuple[float, bool]:
    if abs(value) > limit:
        return (limit if value > 0 else -limit), True
    return value, False


def twist_yaml(lx: float, az: float) -> str:
    return f"{{linear: {{x: {lx}, y: 0.0, z: 0.0}}, angular: {{x: 0.0, y: 0.0, z: {az}}}}}"


# ------------------------------------------------------------------------------ subcommands
def cmd_snapshot(a) -> tuple[dict, int]:
    rc_n, nodes, to_n = run_cmd(["ros2", "node", "list"], a.timeout)
    rc_t, topics, to_t = run_cmd(["ros2", "topic", "list", "-t"], a.timeout)
    lines = [ln.strip() for ln in topics.splitlines() if ln.strip()] if rc_t == 0 else []
    return ({"env": {k: os.environ.get(k) for k in RUN_ENV_KEYS},
             "bridge": bridge_state(),
             "nodes": [ln.strip() for ln in nodes.splitlines() if ln.strip()] if rc_n == 0 else [],
             "topics": lines, "clock_topic_present": any(ln.startswith("/clock ") or ln == "/clock" for ln in lines),
             "ok": rc_n == 0 and rc_t == 0, "timed_out": bool(to_n or to_t),
             "error": None if rc_n == 0 and rc_t == 0 else (nodes if rc_n else topics)[:300]},
            0 if rc_n == 0 and rc_t == 0 else 1)


def cmd_clock(a) -> tuple[dict, int]:
    times: list[float] = []
    for i in range(max(2, a.samples)):
        rc, out, to = run_cmd(["ros2", "topic", "echo", "--once", "/clock"], a.timeout)
        t = parse_clock(out) if rc == 0 else None
        if t is None:
            return ({"advancing": False, "samples": times, "error": "no /clock sample (timed out)" if to else out[:300],
                     "hint": "timeline paused, bridge disabled, or ROS_DOMAIN_ID/RMW mismatch"}, 1)
        times.append(t)
        if i < a.samples - 1:
            time.sleep(a.interval)
    adv = all(b > x for x, b in zip(times, times[1:]))
    return {"advancing": adv, "samples": times}, 0 if adv else 1


def cmd_qos(a) -> tuple[dict, int]:
    rc, out, to = run_cmd(["ros2", "topic", "info", "-v", a.topic], a.timeout)
    if rc != 0:
        return {"topic": a.topic, "error": out[:300], "timed_out": to}, 1
    res = analyze_qos_info(out)
    res["topic"] = a.topic
    return res, 0 if res["compatible"] else 1


def cmd_echo(a) -> tuple[dict, int]:
    rc, out, to = run_cmd(["ros2", "topic", "echo", "--once", a.topic], a.timeout)
    return {"topic": a.topic, "received": rc == 0 and bool(out.strip()), "timed_out": to, "output": out[:4000]}, \
        0 if rc == 0 and out.strip() else 1


def cmd_tf(a) -> tuple[dict, int]:
    rc, out, to = run_cmd(["ros2", "run", "tf2_ros", "tf2_echo", a.source, a.target], a.timeout)
    got = "Translation" in out or "translation" in out
    return {"source": a.source, "target": a.target, "transform_received": got,
            "output": out[:2000], "note": "stamp age must be checked against /clock"}, 0 if got else 1


def _pub_cmd(topic: str, yaml: str, extra: list[str]) -> list[str]:
    return ["ros2", "topic", "pub", *extra, topic, "geometry_msgs/msg/Twist", yaml]


def cmd_stop(a) -> tuple[dict, int]:
    cmd = _pub_cmd(a.topic, ZERO_TWIST, ["--once"])
    if a.dry_run:
        return {"dry_run": True, "commands": [cmd]}, 0
    rc, out, to = run_cmd(cmd, a.timeout)
    return {"published_zero": rc == 0, "timed_out": to, "output": out[:300],
            "note": "verify velocity returns to zero from odometry; a published zero is not proof"}, 0 if rc == 0 else 1


def cmd_safe_move(a) -> tuple[dict, int]:
    if not (0 < a.duration <= MAX_DURATION_S):
        return {"refused": True, "reason": f"duration must be in (0, {MAX_DURATION_S}] s"}, 1
    if a.max_linear <= 0 or a.max_angular <= 0:
        return {"refused": True, "reason": "--max-linear and --max-angular must be positive"}, 2
    lx, c1 = clamp(a.linear_x, a.max_linear)
    az, c2 = clamp(a.angular_z, a.max_angular)
    br = bridge_state()
    if br["external_peer_active"] and not a.allow_bridged_actuation:
        return {"refused": True, "bridge": br,
                "reason": "a ros-bridge to an external peer is active; commands may reach another Pod or a physical robot. "
                          "Get explicit operator authorization, then pass --allow-bridged-actuation."}, 1
    n = max(1, int(a.duration * a.rate))
    move = _pub_cmd(a.topic, twist_yaml(lx, az), ["--rate", str(a.rate), "--times", str(n)])
    stop = _pub_cmd(a.topic, ZERO_TWIST, ["--once"])
    plan = {"linear_x": lx, "angular_z": az, "clamped": bool(c1 or c2), "duration_s": a.duration, "bridge": br,
            "commands": [move, stop]}
    if a.dry_run:
        return {"dry_run": True, **plan}, 0
    results = []
    try:
        rc, out, to = run_cmd(move, a.duration + a.timeout)
        results.append({"step": "move", "rc": rc, "timed_out": to})
    finally:
        rc2, out2, to2 = run_cmd(stop, a.timeout)
        results.append({"step": "stop", "rc": rc2, "timed_out": to2})
    ok = all(r["rc"] == 0 for r in results)
    return {**plan, "results": results, "ok": ok,
            "note": "verify with odometry that velocity returned to zero"}, 0 if ok else 1


def cmd_joint_cmd(a) -> tuple[dict, int]:
    names = [n.strip() for n in a.names.split(",") if n.strip()]
    try:
        positions = [float(p.strip()) for p in a.positions.split(",") if p.strip()]
    except ValueError:
        return {"error": "--positions must be comma-separated floats"}, 2
    if not names or len(names) != len(positions):
        return {"error": "--names and --positions must be non-empty and equal length"}, 2
    clamped = []
    any_clamped = False
    for pos in positions:
        cpos, c = clamp(pos, a.max_abs_pos)
        clamped.append(cpos)
        any_clamped = any_clamped or c
    br = bridge_state()
    if br["external_peer_active"] and not a.allow_bridged_actuation:
        return {"refused": True, "bridge": br,
                "reason": "a ros-bridge to an external peer is active; get explicit operator authorization, "
                          "then pass --allow-bridged-actuation."}, 1
    names_yaml = "[" + ", ".join(repr(n) for n in names) + "]"
    pos_yaml = "[" + ", ".join(str(p) for p in clamped) + "]"
    msg_yaml = f"{{name: {names_yaml}, position: {pos_yaml}}}"
    cmd = ["ros2", "topic", "pub", "--once", a.topic, "sensor_msgs/msg/JointState", msg_yaml]
    plan = {"topic": a.topic, "names": names, "positions": clamped, "clamped": any_clamped, "bridge": br, "commands": [cmd]}
    if a.dry_run:
        return {"dry_run": True, **plan}, 0
    rc, out, to = run_cmd(cmd, a.timeout)
    return {**plan, "ok": rc == 0, "timed_out": to, "output": out[:300]}, 0 if rc == 0 else 1


def cmd_param_provenance(a) -> tuple[dict, int]:
    cmd = ["ros2", "param", "list", a.node]
    env_info = {k: os.environ.get(k) for k in RUN_ENV_KEYS}
    ament_paths = [p for p in (os.environ.get("AMENT_PREFIX_PATH") or "").split(":") if p]
    plan = {"node": a.node, "env": env_info, "ament_prefixes": ament_paths, "commands": [cmd]}
    if a.dry_run:
        return {"dry_run": True, **plan}, 0
    rc, out, to = run_cmd(cmd, a.timeout)
    params = [ln.strip() for ln in out.splitlines() if ln.strip()] if rc == 0 else []
    return {**plan, "ok": rc == 0, "timed_out": to, "param_count": len(params),
            "params": params[:50], "output": out[:300] if rc != 0 else ""}, 0 if rc == 0 else 1


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Bounded ROS 2 probes (JSON).")
    ap.add_argument("--timeout", type=float, default=5.0, help="per-command timeout in seconds (default 5)")
    sub = ap.add_subparsers(dest="command", required=True)
    sub.add_parser("snapshot")
    c = sub.add_parser("clock-check")
    c.add_argument("--samples", type=int, default=2)
    c.add_argument("--interval", type=float, default=0.5)
    q = sub.add_parser("qos-check")
    q.add_argument("--topic", required=True)
    e = sub.add_parser("echo")
    e.add_argument("--topic", required=True)
    t = sub.add_parser("tf-check")
    t.add_argument("--source", required=True)
    t.add_argument("--target", required=True)
    s = sub.add_parser("stop")
    s.add_argument("--topic", default="/cmd_vel")
    s.add_argument("--dry-run", action="store_true")
    m = sub.add_parser("safe-move")
    m.add_argument("--topic", default="/cmd_vel")
    m.add_argument("--linear-x", type=float, default=0.0)
    m.add_argument("--angular-z", type=float, default=0.0)
    m.add_argument("--duration", type=float, required=True)
    m.add_argument("--max-linear", type=float, default=0.5)
    m.add_argument("--max-angular", type=float, default=1.0)
    m.add_argument("--rate", type=float, default=10.0)
    m.add_argument("--dry-run", action="store_true")
    m.add_argument("--allow-bridged-actuation", action="store_true")
    j = sub.add_parser("joint-cmd")
    j.add_argument("--topic", default="/joint_command")
    j.add_argument("--names", required=True, help="comma-separated joint names")
    j.add_argument("--positions", required=True, help="comma-separated target positions (rad)")
    j.add_argument("--max-abs-pos", type=float, default=3.14159)
    j.add_argument("--dry-run", action="store_true")
    j.add_argument("--allow-bridged-actuation", action="store_true")
    pp = sub.add_parser("param-provenance")
    pp.add_argument("--node", required=True, help="target ROS 2 node name")
    pp.add_argument("--dry-run", action="store_true")
    return ap


HANDLERS = {"snapshot": cmd_snapshot, "clock-check": cmd_clock, "qos-check": cmd_qos, "echo": cmd_echo,
            "tf-check": cmd_tf, "stop": cmd_stop, "safe-move": cmd_safe_move, "joint-cmd": cmd_joint_cmd,
            "param-provenance": cmd_param_provenance}


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.timeout <= 0:
        print(json.dumps({"error": "--timeout must be positive"}))
        return 2
    result, rc = HANDLERS[args.command](args)
    print(json.dumps(result, ensure_ascii=False))
    return rc


if __name__ == "__main__":
    sys.exit(main())
