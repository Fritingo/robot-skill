#!/usr/bin/env python3
"""Stdlib-only client for blender-mcp (TCP 127.0.0.1:9876) and headless Blender.

Speaks the newline-delimited JSON protocol: {"type": ..., "params": ...}.
Loopback-only by default; pass --allow-non-loopback to target a remote host.

Exit codes: 0 ok, 1 error/refused, 2 invalid arguments.
"""
from __future__ import annotations

import argparse
import ipaddress
import json
import os
import shutil
import socket
import subprocess
import sys

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 9876


def is_loopback(host: str) -> bool:
    if host in ("localhost", "127.0.0.1", "::1"):
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def send_mcp(host: str, port: int, msg_type: str, params: dict, timeout: float, dry_run: bool) -> tuple[dict, int]:
    payload = {"type": msg_type, "params": params}
    if dry_run:
        return {"dry_run": True, "host": host, "port": port, "payload": payload}, 0
    raw = (json.dumps(payload) + "\n").encode("utf-8")
    try:
        with socket.create_connection((host, port), timeout=timeout) as sock:
            sock.settimeout(timeout)
            sock.sendall(raw)
            chunks: list[bytes] = []
            while True:
                data = sock.recv(65536)
                if not data:
                    break
                chunks.append(data)
                if b"\n" in data:
                    break
        text = b"".join(chunks).decode("utf-8", errors="replace").strip()
        if not text:
            return {"ok": False, "error": "empty response from blender-mcp"}, 1
        try:
            resp = json.loads(text)
            ok = resp.get("status", "success") != "error"
            return {"ok": ok, "response": resp}, 0 if ok else 1
        except json.JSONDecodeError:
            return {"ok": True, "raw": text}, 0
    except OSError as exc:
        return {"ok": False, "host": host, "port": port, "error": str(exc)}, 1


def cmd_health(a: argparse.Namespace) -> tuple[dict, int]:
    if a.dry_run:
        return {"dry_run": True, "host": a.host, "port": a.port, "action": "tcp_connect"}, 0
    try:
        with socket.create_connection((a.host, a.port), timeout=a.timeout):
            return {"ok": True, "host": a.host, "port": a.port, "reachable": True}, 0
    except OSError as exc:
        return {"ok": False, "host": a.host, "port": a.port, "reachable": False, "error": str(exc)}, 1


def cmd_scene_info(a: argparse.Namespace) -> tuple[dict, int]:
    return send_mcp(a.host, a.port, "get_scene_info", {}, a.timeout, a.dry_run)


def cmd_object_info(a: argparse.Namespace) -> tuple[dict, int]:
    return send_mcp(a.host, a.port, "get_object_info", {"name": a.name}, a.timeout, a.dry_run)


def cmd_exec(a: argparse.Namespace) -> tuple[dict, int]:
    if a.file:
        try:
            with open(a.file, encoding="utf-8") as fh:
                code = fh.read()
        except OSError as exc:
            return {"ok": False, "error": f"failed to read {a.file}: {exc}"}, 1
    elif a.code is not None:
        code = a.code
    else:
        return {"ok": False, "error": "provide --code or --file"}, 2
    return send_mcp(a.host, a.port, "execute_code", {"code": code}, a.timeout, a.dry_run)


def cmd_export_usd(a: argparse.Namespace) -> tuple[dict, int]:
    out = os.path.abspath(a.out)
    code = (
        "import bpy\n"
        f"bpy.ops.wm.usd_export(filepath={out!r}, export_materials=True, "
        f"selected_objects_only={bool(a.selected_only)!r})\n"
    )
    return send_mcp(a.host, a.port, "execute_code", {"code": code}, a.timeout, a.dry_run)


def cmd_viewport_screenshot(a: argparse.Namespace) -> tuple[dict, int]:
    params = {"filepath": os.path.abspath(a.out), "max_size": a.max_size}
    return send_mcp(a.host, a.port, "get_viewport_screenshot", params, a.timeout, a.dry_run)


def cmd_run_headless(a: argparse.Namespace) -> tuple[dict, int]:
    blender = a.blender or os.environ.get("BLENDER_BIN") or shutil.which("blender") or "blender"
    cmd = [blender, "--background"]
    if a.blend:
        cmd.append(a.blend)
    cmd.extend(["--python", a.script])
    if a.script_args:
        cmd.append("--")
        cmd.extend(a.script_args)
    if a.dry_run:
        return {"dry_run": True, "command": cmd, "timeout": a.timeout}, 0
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=a.timeout)
        return {
            "ok": proc.returncode == 0,
            "returncode": proc.returncode,
            "command": cmd,
            "stdout": proc.stdout[-4000:],
            "stderr": proc.stderr[-2000:],
        }, 0 if proc.returncode == 0 else 1
    except subprocess.TimeoutExpired:
        return {"ok": False, "timed_out": True, "timeout": a.timeout, "command": cmd}, 1
    except OSError as exc:
        return {"ok": False, "error": str(exc), "command": cmd}, 1


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Blender MCP TCP & headless CLI (JSON).")
    ap.add_argument("--host", default=os.environ.get("BLENDER_MCP_HOST", DEFAULT_HOST))
    ap.add_argument("--port", type=int, default=int(os.environ.get("BLENDER_MCP_PORT", DEFAULT_PORT)))
    ap.add_argument("--timeout", type=float, default=10.0)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--allow-non-loopback", action="store_true")
    sub = ap.add_subparsers(dest="command", required=True)

    sub.add_parser("health")
    sub.add_parser("scene-info")

    oi = sub.add_parser("object-info")
    oi.add_argument("--name", required=True)

    ex = sub.add_parser("exec")
    ex.add_argument("--code")
    ex.add_argument("--file")

    eu = sub.add_parser("export-usd")
    eu.add_argument("--out", required=True)
    eu.add_argument("--selected-only", action="store_true")

    vs = sub.add_parser("viewport-screenshot")
    vs.add_argument("--out", required=True)
    vs.add_argument("--max-size", type=int, default=800)

    rh = sub.add_parser("run-headless")
    rh.add_argument("--script", required=True)
    rh.add_argument("--blend")
    rh.add_argument("--blender")
    rh.add_argument("--timeout", type=float, default=60.0)
    rh.add_argument("script_args", nargs="*")
    return ap


HANDLERS = {
    "health": cmd_health,
    "scene-info": cmd_scene_info,
    "object-info": cmd_object_info,
    "exec": cmd_exec,
    "export-usd": cmd_export_usd,
    "viewport-screenshot": cmd_viewport_screenshot,
    "run-headless": cmd_run_headless,
}


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.timeout <= 0:
        print(json.dumps({"error": "--timeout must be positive"}))
        return 2
    if args.command != "run-headless" and not is_loopback(args.host) and not args.allow_non_loopback:
        print(json.dumps({
            "refused": True,
            "host": args.host,
            "reason": "non-loopback host refused; pass --allow-non-loopback if authorized",
        }))
        return 1
    result, rc = HANDLERS[args.command](args)
    print(json.dumps(result, ensure_ascii=False))
    return rc


if __name__ == "__main__":
    sys.exit(main())
