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
import tempfile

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


AUDIT_CODE = """\
import json, math, bpy, bmesh
from mathutils import Vector

scene = bpy.context.scene
non_unit_scale = []
loose_geom = []
inverted_normals = []
empty_mat_slots = []
missing_materials = []

col_names = [c.name for c in bpy.data.collections]
has_col_collision = "COL_Collision" in bpy.data.collections and len(bpy.data.collections["COL_Collision"].objects) > 0
col_collision_objs = set(bpy.data.collections["COL_Collision"].objects) if "COL_Collision" in bpy.data.collections else set()
col_visual_objs = set(bpy.data.collections["COL_Visual"].objects) if "COL_Visual" in bpy.data.collections else set()

link_aabbs = []
scene_min = [float("inf"), float("inf"), float("inf")]
scene_max = [float("-inf"), float("-inf"), float("-inf")]

for obj in scene.objects:
    if obj.type != "MESH":
        continue
    if any(abs(s - 1.0) > 1e-4 for s in obj.scale):
        non_unit_scale.append({"name": obj.name, "scale": [round(s, 4) for s in obj.scale]})
    if any(slot.material is None for slot in obj.material_slots):
        empty_mat_slots.append(obj.name)
    if obj not in col_collision_objs and len(obj.material_slots) == 0:
        missing_materials.append(obj.name)
    if obj not in col_collision_objs:
        corners = [obj.matrix_world @ Vector(c) for c in obj.bound_box]
        bmin = [min(c[i] for c in corners) for i in range(3)]
        bmax = [max(c[i] for c in corners) for i in range(3)]
        for i in range(3):
            scene_min[i] = min(scene_min[i], bmin[i])
            scene_max[i] = max(scene_max[i], bmax[i])
        if obj in col_visual_objs or obj.name.startswith(("base_link", "link_")):
            link_aabbs.append((obj.name, bmin, bmax))
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    lv = sum(1 for v in bm.verts if not v.link_edges)
    le = sum(1 for e in bm.edges if not e.link_faces)
    if lv or le:
        loose_geom.append({"name": obj.name, "loose_verts": lv, "loose_edges": le})
    if len(bm.faces) > 0:
        bm.verts.ensure_lookup_table()
        center = sum((f.calc_center_median() for f in bm.faces), start=bm.verts[0].co * 0) / len(bm.faces)
        inward = sum(1 for f in bm.faces if f.normal.dot(f.calc_center_median() - center) < 0)
        if inward > len(bm.faces) * 0.5:
            inverted_normals.append(obj.name)
    bm.free()

detached_links = []
if len(link_aabbs) >= 2:
    for i, (name_i, min_i, max_i) in enumerate(link_aabbs):
        best_gap = float("inf")
        for j, (_name_j, min_j, max_j) in enumerate(link_aabbs):
            if i == j:
                continue
            dx = max(0.0, max(min_i[0] - max_j[0], min_j[0] - max_i[0]))
            dy = max(0.0, max(min_i[1] - max_j[1], min_j[1] - max_i[1]))
            dz = max(0.0, max(min_i[2] - max_j[2], min_j[2] - max_i[2]))
            gap = math.sqrt(dx * dx + dy * dy + dz * dz)
            if gap < best_gap:
                best_gap = gap
        if best_gap > 0.005:
            detached_links.append({"name": name_i, "min_gap_m": round(best_gap, 4)})

if scene_min[0] < float("inf"):
    s_center = [round((scene_min[i] + scene_max[i]) * 0.5, 4) for i in range(3)]
    s_rad = round(math.sqrt(sum(((scene_max[i] - scene_min[i]) * 0.5) ** 2 for i in range(3))), 4)
    fov_v = 2.0 * math.atan(24.0 / (2.0 * 35.0))
    rec_dist = round((s_rad / max(math.sin(fov_v * 0.5), 1e-4)) * 1.25, 4)
    s_min = [round(v, 4) for v in scene_min]
    s_max = [round(v, 4) for v in scene_max]
else:
    s_min, s_max, s_center, s_rad, rec_dist = None, None, None, 0.0, 0.0

report = {
    "unit_system": scene.unit_settings.system,
    "scale_length": scene.unit_settings.scale_length,
    "collections": col_names,
    "has_col_collision": has_col_collision,
    "non_unit_scale": non_unit_scale,
    "loose_geometry": loose_geom,
    "inverted_normals": inverted_normals,
    "empty_material_slots": empty_mat_slots,
    "missing_materials": missing_materials,
    "detached_links": detached_links,
    "scene_bbox_min": s_min,
    "scene_bbox_max": s_max,
    "scene_bbox_center": s_center,
    "scene_bbox_radius": s_rad,
    "recommended_camera_distance_m": rec_dist,
}
report["ok"] = (
    has_col_collision
    and not non_unit_scale
    and not loose_geom
    and not inverted_normals
    and not empty_mat_slots
    and not missing_materials
    and not detached_links
)
print("AUDIT_JSON:" + json.dumps(report))
"""


def cmd_scene_audit(a: argparse.Namespace) -> tuple[dict, int]:
    if not a.headless:
        return send_mcp(a.host, a.port, "execute_code", {"code": AUDIT_CODE}, a.timeout, a.dry_run)
    blender = a.blender or os.environ.get("BLENDER_BIN") or shutil.which("blender") or "blender"
    if a.dry_run:
        cmd = [blender, "--background"]
        if a.blend:
            cmd.append(a.blend)
        cmd.extend(["--python", "<temp_audit.py>"])
        return {"dry_run": True, "headless": True, "command": cmd, "timeout": a.timeout}, 0
    with tempfile.NamedTemporaryFile("w", suffix="_audit.py", delete=False, encoding="utf-8") as tf:
        tf.write(AUDIT_CODE)
        tmp_path = tf.name
    try:
        cmd = [blender, "--background"]
        if a.blend:
            cmd.append(a.blend)
        cmd.extend(["--python", tmp_path])
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=a.timeout)
        for line in proc.stdout.splitlines():
            if line.startswith("AUDIT_JSON:"):
                report = json.loads(line[len("AUDIT_JSON:"):])
                return report, 0 if report.get("ok") else 1
        return {
            "ok": False,
            "returncode": proc.returncode,
            "stdout": proc.stdout[-2000:],
            "stderr": proc.stderr[-2000:],
        }, 1
    except subprocess.TimeoutExpired:
        return {"ok": False, "timed_out": True, "timeout": a.timeout}, 1
    except OSError as exc:
        return {"ok": False, "error": str(exc)}, 1
    finally:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass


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

    sa = sub.add_parser("scene-audit")
    sa.add_argument("--headless", action="store_true")
    sa.add_argument("--blend")
    sa.add_argument("--blender")
    return ap


HANDLERS = {
    "health": cmd_health,
    "scene-info": cmd_scene_info,
    "object-info": cmd_object_info,
    "exec": cmd_exec,
    "export-usd": cmd_export_usd,
    "viewport-screenshot": cmd_viewport_screenshot,
    "run-headless": cmd_run_headless,
    "scene-audit": cmd_scene_audit,
}


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.timeout <= 0:
        print(json.dumps({"error": "--timeout must be positive"}))
        return 2
    if args.command != "run-headless" and not (args.command == "scene-audit" and args.headless) and not is_loopback(args.host) and not args.allow_non_loopback:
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
