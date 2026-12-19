#!/usr/bin/env python3
"""Loopback client for the Isaac Sim ``isaacsim.code_editor.python_server`` (default 127.0.0.1:8226).

Wire protocol: send UTF-8 Python source (or a JSON envelope such as {"introspect": "status"}),
half-close the socket, read until EOF, parse the JSON reply.

Security: the server executes arbitrary Python as the user who launched Isaac Sim. This client
refuses non-loopback hosts unless --allow-non-loopback is given. Never forward the port off-host.
Use --dry-run to print the payload without connecting. Python 3.10+ standard library only.

Exit codes: 0 status ok, 1 execution/connection failure, 2 invalid arguments.
"""
from __future__ import annotations

import argparse
import ipaddress
import json
import os
import socket
import sys

LOOPBACK_NAMES = {"localhost"}


def is_loopback(host: str) -> bool:
    if host in LOOPBACK_NAMES:
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def send_and_receive(host: str, port: int, payload: str, timeout: float) -> dict:
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.settimeout(timeout)
        sock.sendall(payload.encode("utf-8"))
        sock.shutdown(socket.SHUT_WR)
        chunks = []
        while True:
            data = sock.recv(65536)
            if not data:
                break
            chunks.append(data)
    raw = b"".join(chunks).decode("utf-8", errors="replace")
    try:
        return json.loads(raw)
    except ValueError:
        return {"status": "error", "output": raw, "error": "non-JSON reply"}


STAGE_INFO = """\
import omni.usd
stage = omni.usd.get_context().get_stage()
if stage is None:
    print("no stage")
else:
    prims = list(stage.Traverse())
    print("root_layer:", stage.GetRootLayer().identifier)
    print("prim_count:", len(prims))
    print("default_prim:", stage.GetDefaultPrim().GetPath() if stage.GetDefaultPrim() else None)
    print("layers:", len(stage.GetUsedLayers()))
"""

ROS_TOPICS = """\
import omni.graph.core as og
found = []
for g in og.get_all_graphs():
    for n in g.get_nodes():
        t = n.get_type_name()
        if "ros2" in t.lower():
            found.append((g.get_path_to_graph(), n.get_prim_path(), t))
print("ros2_nodes:", len(found))
for item in found[:50]:
    print(item)
"""


def open_stage_code(usd_path: str) -> str:
    return (
        "import omni.usd\n"
        f"ok = omni.usd.get_context().open_stage({usd_path!r})\n"
        "print('open_stage:', ok)\n"
    )


def prim_info_code(prim_path: str) -> str:
    return (
        "import omni.usd\n"
        "stage = omni.usd.get_context().get_stage()\n"
        f"prim = stage.GetPrimAtPath({prim_path!r}) if stage else None\n"
        "if not prim or not prim.IsValid():\n"
        f"    print('invalid prim:', {prim_path!r})\n"
        "else:\n"
        "    print('path:', prim.GetPath(), 'type:', prim.GetTypeName())\n"
        "    print('schemas:', prim.GetAppliedSchemas())\n"
        "    print('children:', [str(c.GetPath()) for c in prim.GetChildren()][:30])\n"
    )


def set_asset_root_code(asset_root: str) -> str:
    return (
        "import os, carb\n"
        f"os.environ['ISAACSIM_ASSET_ROOT'] = {asset_root!r}\n"
        "carb.settings.get_settings().set('/persistent/isaac/asset_root/default', "
        f"{asset_root!r})\n"
        f"print('asset_root set:', {asset_root!r})\n"
    )


def console_log_code(lines: int) -> str:
    return (
        "import glob, os, carb\n"
        "log_dir = carb.tokens.get_tokens_interface().resolve('${logs}')\n"
        "logs = sorted(glob.glob(os.path.join(log_dir, '*.log')), key=os.path.getmtime)\n"
        "if not logs:\n"
        "    print('no log files in', log_dir)\n"
        "else:\n"
        "    with open(logs[-1], encoding='utf-8', errors='replace') as fh:\n"
        f"        tail = fh.readlines()[-{int(lines)}:]\n"
        "    print('log:', logs[-1])\n"
        "    print(''.join(tail))\n"
    )


def sim_control_code(action: str) -> str:
    return (
        "import omni.timeline\n"
        "tl = omni.timeline.get_timeline_interface()\n"
        f"action = {action!r}\n"
        "if action == 'play':\n    tl.play()\n"
        "elif action == 'pause':\n    tl.pause()\n"
        "elif action == 'stop':\n    tl.stop()\n"
        "elif action == 'step':\n"
        "    import omni.kit.app\n"
        "    omni.kit.app.get_app().update()\n"
        "print('playing:', tl.is_playing(), 'time:', tl.get_current_time())\n"
    )


def screenshot_code(out: str) -> str:
    return (
        "from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file\n"
        "vp = get_active_viewport()\n"
        f"capture_viewport_to_file(vp, {out!r})\n"
        f"print('capture requested:', {out!r})\n"
    )


def shutdown_code() -> str:
    return (
        "import omni.kit.app\n"
        "omni.kit.app.get_app().post_quit()\n"
        "print('quit requested')\n"
    )


def build_payload(args: argparse.Namespace) -> str:
    c = args.command
    if c == "health":
        return json.dumps({"introspect": "status"})
    if c == "stage-info":
        return STAGE_INFO
    if c == "ros-topics-check":
        return ROS_TOPICS
    if c == "open-stage":
        return open_stage_code(args.usd)
    if c == "prim-info":
        return prim_info_code(args.prim)
    if c == "set-asset-root":
        return set_asset_root_code(args.path)
    if c == "console-log":
        return console_log_code(args.lines)
    if c == "sim-control":
        return sim_control_code(args.action)
    if c == "screenshot":
        return screenshot_code(args.out)
    if c == "shutdown":
        return shutdown_code()
    if c == "eval":
        if args.file:
            with open(args.file, encoding="utf-8") as fh:
                return fh.read()
        return args.code
    raise ValueError(f"unknown command {c}")


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Loopback client for the Isaac Sim python_server.")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=int(os.environ.get("ISAAC_SIM_API_PORT", "8226")))
    ap.add_argument("--timeout", type=float, default=30.0, help="socket timeout in seconds")
    ap.add_argument("--dry-run", action="store_true", help="print the payload, do not connect")
    ap.add_argument("--allow-non-loopback", action="store_true", help="permit a non-loopback host (unsafe)")
    sub = ap.add_subparsers(dest="command", required=True)
    sub.add_parser("health", help="server status introspection")
    sub.add_parser("stage-info", help="prim count, layers, default prim")
    sub.add_parser("ros-topics-check", help="list ROS 2 OmniGraph nodes in the open stage")
    os_p = sub.add_parser("open-stage", help="open a USD stage")
    os_p.add_argument("--usd", required=True, help="path to USD file")
    pi_p = sub.add_parser("prim-info", help="inspect a USD prim's type, schemas, and children")
    pi_p.add_argument("--prim", required=True, help="USD prim path, e.g. /World/Robot")
    ar_p = sub.add_parser("set-asset-root", help="set ISAACSIM_ASSET_ROOT and persistent asset root")
    ar_p.add_argument("--path", required=True, help="local asset root directory (e.g. /opt/isaac-assets)")
    cl_p = sub.add_parser("console-log", help="tail the latest Kit console log")
    cl_p.add_argument("--lines", type=int, default=50, help="number of trailing lines")
    sc = sub.add_parser("sim-control", help="timeline control")
    sc.add_argument("--action", required=True, choices=["play", "pause", "stop", "step"])
    sp = sub.add_parser("screenshot", help="capture the active viewport to a PNG (path on the Isaac host)")
    sp.add_argument("--out", required=True)
    ev = sub.add_parser("eval", help="run Python source in the Isaac process")
    g = ev.add_mutually_exclusive_group(required=True)
    g.add_argument("--code")
    g.add_argument("--file")
    sub.add_parser("shutdown", help="ask Isaac Sim to quit")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if not is_loopback(args.host) and not args.allow_non_loopback:
        print(json.dumps({
            "status": "error",
            "error": (
                f"refusing non-loopback host '{args.host}'; "
                "the server executes arbitrary Python. Use --allow-non-loopback only if you accept that."
            ),
        }))
        return 2
    try:
        payload = build_payload(args)
    except (OSError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}))
        return 2
    if args.dry_run:
        print(json.dumps({"dry_run": True, "host": args.host, "port": args.port, "payload": payload}, ensure_ascii=False))
        return 0
    try:
        reply = send_and_receive(args.host, args.port, payload, args.timeout)
    except (OSError, socket.timeout) as exc:
        print(json.dumps({
            "status": "error",
            "error": f"cannot reach {args.host}:{args.port}: {exc}",
            "hint": "launch-isaac-sim --headless --enable isaacsim.code_editor.python_server",
        }))
        return 1
    print(json.dumps(reply, ensure_ascii=False))
    return 0 if reply.get("status") == "ok" else 1


if __name__ == "__main__":
    sys.exit(main())
