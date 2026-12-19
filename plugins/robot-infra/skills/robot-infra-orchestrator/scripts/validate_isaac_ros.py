#!/usr/bin/env python3
"""Static QA gate for Isaac Sim 6.x / ROS 2 Jazzy deliverables (verification levels L0-L1).

Modes (combinable, --script repeatable):
  --script FILE.py     AST checks for an Isaac Sim / rclpy Python script
  --ros-ws DIR         static checks of ROS 2 packages (setup.py data_files, use_sim_time, QoS pairs)
  --image FILE.png     decode a PNG (8-bit gray/RGB/RGBA, non-interlaced) and reject black frames
  --plugin-dir DIR     validate an Antigravity plugin bundle (manifest, rules, skills, links)

Nothing is executed or imported from the inspected files. Python 3.10+ standard library only.
Exit codes: 0 no error, 1 at least one error (or warning with --strict), 2 invalid arguments or path.
A clean result is L0-L1 evidence only; it says nothing about runtime or hardware behavior.
"""
from __future__ import annotations

import argparse
import ast
import json
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET
import zlib

SPIN_NAMES = {"spin", "spin_once", "spin_some", "spin_until_future_complete"}
CALLBACK_REGISTRARS = {"create_subscription", "create_timer", "create_service"}
PLUGIN_KEYS = {"name", "displayName", "version", "description", "logo", "suggestedPrompts",
               "author", "homepage", "repository", "disabled"}
PRIVATE_IP = re.compile(r"\b(?:10\.\d{1,3}\.\d{1,3}\.\d{1,3}|192\.168\.\d{1,3}\.\d{1,3}|"
                        r"172\.(?:1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3})\b")
HOME_PATH = re.compile(r"(?:/home/[A-Za-z0-9_.\-]+/|[A-Za-z]:\\+Users\\+[A-Za-z0-9_.\-]+)")
REPORT_HOME_PATH = re.compile(r"(?:/home/(?!dev/)[A-Za-z0-9_.\-]+/|[A-Za-z]:\\+Users\\+[A-Za-z0-9_.\-]+)")
CLOUD_URL = re.compile(r"\b(?:s3|omniverse)://")


def _read(path: str) -> str:
    with open(path, encoding="utf-8", errors="replace") as fh:
        return fh.read()


def _read_bytes(path: str) -> bytes:
    with open(path, "rb") as fh:
        return fh.read()


def finding(sev: str, code: str, file: str, line: int | None, msg: str) -> dict:
    return {"severity": sev, "code": code, "file": file, "line": line, "message": msg}


# --------------------------------------------------------------------------- script checks
def _docstring_nodes(tree: ast.AST) -> set[int]:
    ids: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            body = getattr(node, "body", [])
            if body and isinstance(body[0], ast.Expr) and isinstance(getattr(body[0], "value", None), ast.Constant) \
                    and isinstance(body[0].value.value, str):
                ids.add(id(body[0].value))
    return ids


def _call_name(call: ast.Call) -> str | None:
    f = call.func
    if isinstance(f, ast.Name):
        return f.id
    if isinstance(f, ast.Attribute):
        return f.attr
    return None


def _contains(node: ast.AST, target: ast.AST) -> bool:
    return any(n is target for n in ast.walk(node))


def check_script(path: str) -> list[dict]:
    out: list[dict] = []
    try:
        with open(path, encoding="utf-8") as fh:
            src = fh.read()
        tree = ast.parse(src, filename=path)
    except (OSError, SyntaxError, UnicodeDecodeError) as exc:
        return [finding("error", "unreadable", path, getattr(exc, "lineno", None), f"cannot parse: {exc}")]

    docs = _docstring_nodes(tree)
    strings = [(n.value, n.lineno) for n in ast.walk(tree)
               if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docs]

    # deprecated namespaces
    for n in ast.walk(tree):
        mods: list[str] = []
        if isinstance(n, ast.ImportFrom) and n.module:
            mods = [n.module]
        elif isinstance(n, ast.Import):
            mods = [a.name for a in n.names]
        for m in mods:
            if m.startswith("omni.isaac"):
                out.append(finding("error", "deprecated-namespace", path, n.lineno,
                                   f"'{m}' is deprecated on Kit 110; use isaacsim.* (or isaaclab.*)."))
    for text, line in strings:
        if "omni.isaac" in text:
            out.append(finding("error", "deprecated-namespace", path, line,
                               "string references the deprecated omni.isaac.* namespace "
                               "(OmniGraph node types are isaacsim.ros2.bridge.*)."))
        if HOME_PATH.search(text):
            out.append(finding("error", "hardcoded-path", path, line,
                               "hardcoded user home path; use $HOME, an env var or an argument."))
        if CLOUD_URL.search(text):
            out.append(finding("error", "cloud-url", path, line,
                               "s3:// or omniverse:// URL; resolve with get_assets_root_path() (air-gapped)."))
        if PRIVATE_IP.search(text):
            out.append(finding("error", "hardcoded-ip", path, line,
                               "bare private IP; parameterize via an env var or argument."))

    # SimulationApp
    sim_calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and _call_name(n) == "SimulationApp"]
    for call in sim_calls:
        cfg = call.args[0] if call.args else next((k.value for k in call.keywords if k.arg == "launch_config"), None)
        if cfg is None:
            out.append(finding("error", "simapp-size", path, call.lineno,
                               "SimulationApp() without a config; set explicit width and height."))
        elif isinstance(cfg, ast.Dict):
            keys = {k.value for k in cfg.keys if isinstance(k, ast.Constant)}
            missing = [k for k in ("width", "height") if k not in keys]
            if missing:
                out.append(finding("error", "simapp-size", path, call.lineno,
                                   f"SimulationApp config lacks {', '.join(missing)} (swapchain size mismatch)."))
    if sim_calls:
        first = min(sim_calls, key=lambda c: c.lineno)
        idx = next((i for i, st in enumerate(tree.body) if _contains(st, first)), 0)
        for st in tree.body[:idx]:
            mod = None
            if isinstance(st, ast.ImportFrom):
                if any(a.name == "SimulationApp" for a in st.names):
                    continue
                mod = st.module or ""
            elif isinstance(st, ast.Import):
                names = [a.name for a in st.names]
                mod = next((x for x in names if x.split(".")[0] in ("isaacsim", "omni")), None)
                if mod is not None and mod == "isaacsim":
                    mod = None
            if mod and (mod.startswith("isaacsim.") or mod == "omni" or mod.startswith("omni.")
                        or mod == "isaacsim"):
                out.append(finding("error", "import-before-simapp", path, st.lineno,
                                   f"'{mod}' imported before SimulationApp(...); create the app first."))
        if "portable-root" not in src and "ISAAC_KIT_PORTABLE_ROOT" not in src:
            out.append(finding("warn", "portable-root", path, first.lineno,
                               "no --portable-root handling; on robot-infra the Isaac PVC is read-only."))
        physics_only = any(isinstance(d, ast.Dict) and any(
            isinstance(k, ast.Constant) and k.value == "renderer" and isinstance(v, ast.Constant) and v.value is None
            for k, v in zip(d.keys, d.values)) for d in ast.walk(tree))
        if not physics_only and not ("DomeLight" in src and "DistantLight" in src):
            out.append(finding("warn", "no-lights", path, first.lineno,
                               "rendering enabled but no DomeLight + DistantLight (black frames)."))
        closes = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                  and n.func.attr == "close" and isinstance(n.func.value, ast.Name)
                  and n.func.value.id in ("simulation_app", "app", "sim_app")]
        if closes and "SIGALRM" not in src:
            out.append(finding("warn", "close-guard", path, closes[0].lineno,
                               "SimulationApp.close() without a SIGALRM watchdog (carb.tasking shutdown deadlock)."))
    if any(t == "PathTracing" for t, _ in strings):
        ln = next(line for t, line in strings if t == "PathTracing")
        out.append(finding("warn", "pathtracing", path, ln,
                           "PathTracing is too slow for iteration; use RayTracedLighting except final shots."))
    if any("ROS2Publish" in t for t, _ in strings) and not any("OnPlaybackTick" in t for t, _ in strings):
        ln = next(line for t, line in strings if "ROS2Publish" in t)
        out.append(finding("warn", "playback-tick", path, ln,
                           "ROS2Publish* node without OnPlaybackTick; bridge graphs are play-gated."))
    if "LaserScan" in src and re.search(r"\.ranges\b", src) and not re.search(
            r"range_min|range_max|isfinite|isinf|isnan", src):
        out.append(finding("warn", "scan-ranges", path, None,
                           "LaserScan.ranges used without range_min/range_max or an isfinite check."))

    # blocking spin inside callbacks
    cb_names: set[str] = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and _call_name(n) in CALLBACK_REGISTRARS:
            for a in list(n.args) + [k.value for k in n.keywords]:
                if isinstance(a, ast.Attribute):
                    cb_names.add(a.attr)
                elif isinstance(a, ast.Name):
                    cb_names.add(a.id)
    for n in ast.walk(tree):
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and (
                n.name.endswith("callback") or n.name in cb_names):
            for c in ast.walk(n):
                if isinstance(c, ast.Call) and _call_name(c) in SPIN_NAMES:
                    out.append(finding("error", "blocking-spin", path, c.lineno,
                                       f"{_call_name(c)}() inside callback '{n.name}' blocks the executor."))
    return out


# --------------------------------------------------------------------------- ROS workspace
def _qos_of(expr: ast.AST | None) -> tuple[str, str]:
    if expr is None:
        return "RELIABLE", "VOLATILE"
    text = ast.unparse(expr)
    if "qos_profile_sensor_data" in text or "BEST_EFFORT" in text:
        rel = "BEST_EFFORT"
    else:
        rel = "RELIABLE"
    dur = "TRANSIENT_LOCAL" if "TRANSIENT_LOCAL" in text else "VOLATILE"
    return rel, dur


ROS_COMMON_PKGS = {
    "rclpy", "std_msgs", "geometry_msgs", "sensor_msgs", "nav_msgs", "trajectory_msgs",
    "control_msgs", "tf2_ros", "tf2_geometry_msgs", "cv_bridge", "image_transport",
    "moveit_msgs", "launch", "launch_ros", "ament_index_python", "builtin_interfaces",
    "diagnostic_msgs", "visualization_msgs", "action_msgs", "example_interfaces",
}


def _parse_package_xml(xml_path: str) -> tuple[str | None, set[str]]:
    try:
        root = ET.parse(xml_path).getroot()
    except (OSError, ET.ParseError):
        return None, set()
    name_el = root.find("name")
    pkg_name = name_el.text.strip() if name_el is not None and name_el.text else None
    deps: set[str] = set()
    for tag in ("depend", "exec_depend", "build_depend", "build_export_depend", "test_depend"):
        for el in root.findall(tag):
            if el.text and el.text.strip():
                deps.add(el.text.strip())
    return pkg_name, deps


def _parse_console_scripts(setup_text: str) -> set[str]:
    scripts: set[str] = set()
    for m in re.finditer(r"['\"]([A-Za-z0-9_.\-]+)\s*=\s*[A-Za-z0-9_.\-]+:[A-Za-z0-9_]+['\"]", setup_text):
        scripts.add(m.group(1))
    return scripts


def check_ros_ws(root: str) -> list[dict]:
    out: list[dict] = []
    pkgs = []
    for d, _dirs, files in os.walk(root):
        if "package.xml" in files:
            pkgs.append(d)
    if not pkgs:
        return [finding("warn", "no-packages", root, None, "no package.xml found under the directory.")]
    pubs: dict[str, list[tuple]] = {}
    subs: dict[str, list[tuple]] = {}
    for pkg in pkgs:
        pkg_name, pkg_deps = _parse_package_xml(os.path.join(pkg, "package.xml"))
        setup = os.path.join(pkg, "setup.py")
        console_scripts: set[str] | None = None
        if os.path.isfile(setup):
            text = _read(setup)
            console_scripts = _parse_console_scripts(text)
            for sub in ("launch", "config", "urdf", "params"):
                if os.path.isdir(os.path.join(pkg, sub)) and not re.search(rf"['\"]{sub}['\"]|\b{sub}/|\b{sub}\b", text):
                    out.append(finding("error", "install-rules", setup, None,
                                       f"'{sub}/' exists but setup.py data_files does not install it."))
        for d, _dirs, files in os.walk(pkg):
            for f in files:
                p = os.path.join(d, f)
                if f.endswith(".launch.py"):
                    t = _read(p)
                    if re.search(r"nav2|moveit|isaac|gazebo|\bsim", t, re.I) and "use_sim_time" not in t:
                        out.append(finding("warn", "use-sim-time", p, None,
                                           "launch file references simulation/Nav2/MoveIt but never sets use_sim_time."))
                    if console_scripts is not None:
                        try:
                            ltree = ast.parse(t)
                        except SyntaxError:
                            ltree = None
                        if ltree is not None:
                            for n in ast.walk(ltree):
                                if isinstance(n, ast.Call) and _call_name(n) == "Node":
                                    exe_kw = next((k.value for k in n.keywords if k.arg == "executable"), None)
                                    pkg_kw = next((k.value for k in n.keywords if k.arg == "package"), None)
                                    node_pkg = pkg_kw.value if isinstance(pkg_kw, ast.Constant) and isinstance(pkg_kw.value, str) else None
                                    if isinstance(exe_kw, ast.Constant) and isinstance(exe_kw.value, str):
                                        if (node_pkg is None or node_pkg == pkg_name) and exe_kw.value not in console_scripts:
                                            out.append(finding("warn", "missing-executable", p, n.lineno,
                                                               f"launch Node references executable '{exe_kw.value}' not found in setup.py console_scripts."))
                elif f.endswith(".py") and f != "setup.py":
                    try:
                        tree = ast.parse(_read(p))
                    except SyntaxError:
                        continue
                    for n in ast.walk(tree):
                        if isinstance(n, (ast.Import, ast.ImportFrom)):
                            mods = [a.name.split(".")[0] for a in n.names] if isinstance(n, ast.Import) else (
                                [n.module.split(".")[0]] if n.module else []
                            )
                            for mod in mods:
                                if mod in ROS_COMMON_PKGS and mod != pkg_name and mod not in pkg_deps:
                                    out.append(finding("warn", "undeclared-ros-dep", p, n.lineno,
                                                       f"imports '{mod}' which is not declared in package.xml."))
                        if isinstance(n, ast.Call) and _call_name(n) in ("create_publisher", "create_subscription"):
                            is_pub = _call_name(n) == "create_publisher"
                            topic_i, qos_i = (1, 2) if is_pub else (1, 3)
                            if len(n.args) > topic_i and isinstance(n.args[topic_i], ast.Constant) \
                                    and isinstance(n.args[topic_i].value, str):
                                qos = n.args[qos_i] if len(n.args) > qos_i else next(
                                    (k.value for k in n.keywords if k.arg in ("qos_profile", "qos")), None)
                                (pubs if is_pub else subs).setdefault(n.args[topic_i].value, []).append(
                                    (p, n.lineno, *_qos_of(qos)))
                                if qos is None:
                                    out.append(finding("warn", "missing-qos", p, n.lineno,
                                                       "no explicit QoS argument."))
    for topic, plist in pubs.items():
        for pp, pl, prel, pdur in plist:
            for sp, sl, srel, sdur in subs.get(topic, []):
                if prel == "BEST_EFFORT" and srel == "RELIABLE":
                    out.append(finding("error", "qos-incompatible", sp, sl,
                                       f"{topic}: BEST_EFFORT publisher ({os.path.basename(pp)}:{pl}) "
                                       "cannot satisfy a RELIABLE subscriber."))
                if pdur == "VOLATILE" and sdur == "TRANSIENT_LOCAL":
                    out.append(finding("error", "qos-incompatible", sp, sl,
                                       f"{topic}: VOLATILE publisher cannot satisfy a TRANSIENT_LOCAL subscriber."))
                if pdur == "TRANSIENT_LOCAL" and sdur == "VOLATILE":
                    out.append(finding("warn", "qos-late-joiner", sp, sl,
                                       f"{topic}: VOLATILE subscriber receives no retained TRANSIENT_LOCAL sample."))
    return out


# --------------------------------------------------------------------------- PNG
def decode_png(path: str) -> dict:
    with open(path, "rb") as fh:
        data = fh.read()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG file")
    pos, ihdr, idat = 8, None, bytearray()
    while pos + 8 <= len(data):
        (length,) = struct.unpack(">I", data[pos:pos + 4])
        ctype = data[pos + 4:pos + 8]
        body = data[pos + 8:pos + 8 + length]
        if ctype == b"IHDR":
            ihdr = struct.unpack(">IIBBBBB", body)
        elif ctype == b"IDAT":
            idat += body
        elif ctype == b"IEND":
            break
        pos += 12 + length
    if not ihdr:
        raise ValueError("missing IHDR")
    w, h, depth, ctype_, _comp, _filt, interlace = ihdr
    if depth != 8 or interlace != 0 or ctype_ not in (0, 2, 6):
        raise ValueError(f"unsupported PNG (depth={depth}, color type={ctype_}, interlace={interlace})")
    bpp = {0: 1, 2: 3, 6: 4}[ctype_]
    raw = zlib.decompress(bytes(idat))
    stride = w * bpp
    prev = bytearray(stride)
    total = 0
    count = 0
    mx = 0
    off = 0
    for _ in range(h):
        ft = raw[off]
        row = bytearray(raw[off + 1:off + 1 + stride])
        off += 1 + stride
        if ft == 1:
            for i in range(bpp, stride):
                row[i] = (row[i] + row[i - bpp]) & 255
        elif ft == 2:
            row = bytearray((a + b) & 255 for a, b in zip(row, prev))
        elif ft == 3:
            for i in range(stride):
                left = row[i - bpp] if i >= bpp else 0
                row[i] = (row[i] + ((left + prev[i]) >> 1)) & 255
        elif ft == 4:
            for i in range(stride):
                a = row[i - bpp] if i >= bpp else 0
                b = prev[i]
                c = prev[i - bpp] if i >= bpp else 0
                pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                pr = a if pa <= pb and pa <= pc else (b if pb <= pc else c)
                row[i] = (row[i] + pr) & 255
        elif ft != 0:
            raise ValueError(f"bad filter type {ft}")
        for px in range(w):
            base = px * bpp
            chans = row[base:base + (1 if bpp == 1 else 3)]
            total += sum(chans)
            count += len(chans)
            mx = max(mx, max(chans))
        prev = row
    return {"width": w, "height": h, "size_kb": round(len(data) / 1024, 1),
            "mean_rgb": round(total / count, 2) if count else 0.0, "max_rgb": mx}


def check_image(path: str, mode: str = "render") -> list[dict]:
    try:
        st = decode_png(path)
    except (OSError, ValueError, zlib.error) as exc:
        return [finding("error", "image-unreadable", path, None, str(exc))]
    out = [finding("info", "image-stats", path, None, json.dumps(st))]
    if mode == "ui":
        if st["max_rgb"] == 0 or st["mean_rgb"] <= 5:
            out.append(finding("error", "image-black", path, None,
                               f"UI frame is black (mean RGB {st['mean_rgb']}, max {st['max_rgb']})."))
        elif st["size_kb"] < 30:
            out.append(finding("warn", "image-small", path, None,
                               f"UI file is {st['size_kb']} KB (< 30 KB); may be blank."))
        return out
    if st["max_rgb"] == 0 or st["mean_rgb"] <= 20:
        out.append(finding("error", "image-black", path, None,
                           f"frame is black or too dark (mean RGB {st['mean_rgb']}, max {st['max_rgb']}); "
                           "add DomeLight + DistantLight, warm up the renderer."))
    else:
        if st["mean_rgb"] <= 30:
            out.append(finding("warn", "image-dark", path, None, f"mean RGB {st['mean_rgb']} <= 30."))
        if st["size_kb"] < 150:
            out.append(finding("warn", "image-small", path, None,
                               f"file is {st['size_kb']} KB (< 150 KB); may be flat or low-energy."))
    return out


def _find_repo_root(start_dir: str) -> str:
    cur = os.path.abspath(start_dir)
    while True:
        if os.path.exists(os.path.join(cur, ".git")):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            return os.path.abspath(start_dir)
        cur = parent


def check_report(path: str) -> list[dict]:
    out: list[dict] = []
    try:
        text = _read(path)
    except OSError as exc:
        return [finding("error", "unreadable", path, None, f"cannot read report: {exc}")]

    abs_report = os.path.abspath(path)
    report_dir = os.path.dirname(abs_report)
    repo_root = _find_repo_root(report_dir)

    secret_pat = r"ghp" + r"_[A-Za-z0-9]{20,}|github" + r"_pat_[A-Za-z0-9_]+|BEGIN [A-Z ]*PRIVATE KEY"
    if re.search(secret_pat, text):
        out.append(finding("error", "report-secret-leak", path, None, "potential secret/token/private key detected."))
    if REPORT_HOME_PATH.search(text) or re.search(r"docker\s+exec\s+-u\s+dio\b", text):
        out.append(finding("warn", "report-hardcoded-path", path, None,
                           "hardcoded host home path or user-specific docker exec; parameterize with $USER / $REPO (fixed container /home/dev is allowed)."))

    link_re = re.compile(r"\]\(([^)\s#]+)(?:#[^)]*)?\)")
    for m in link_re.finditer(text):
        target = m.group(1)
        if re.match(r"^(?:https?|mailto|file|sidecar):", target) or target.startswith("#"):
            continue
        resolved = os.path.abspath(os.path.join(report_dir, target))
        if os.path.commonpath([repo_root, resolved]) != repo_root:
            out.append(finding("error", "report-link-escape", path, None,
                               f"link '{target}' escapes repository root ({repo_root})."))
            continue
        if not os.path.exists(resolved):
            out.append(finding("error", "report-broken-link", path, None,
                               f"link '{target}' does not resolve to an existing file."))
            continue
        if os.path.isfile(resolved):
            sz = os.path.getsize(resolved)
            if sz > 20 * 1024 * 1024:
                out.append(finding("error", "report-media-too-large", path, None,
                                   f"linked file '{target}' is {round(sz / (1024 * 1024), 2)} MB (> 20 MB GitHub limit)."))
            elif target.lower().endswith(".gif") and sz > int(3.5 * 1024 * 1024):
                out.append(finding("warn", "report-gif-heavy", path, None,
                                   f"GIF '{target}' is {round(sz / (1024 * 1024), 2)} MB (> 3.5 MB); optimize palette/fps."))
    return out


# --------------------------------------------------------------------------- plugin bundle
def parse_frontmatter(text: str) -> dict | None:
    lines = text.splitlines()
    if not lines or lines[0].strip() != "---":
        return None
    try:
        end = next(i for i in range(1, len(lines)) if lines[i].strip() == "---")
    except StopIteration:
        return None
    meta: dict = {}
    i = 1
    while i < end:
        m = re.match(r"^([A-Za-z][\w-]*):\s*(.*)$", lines[i])
        if m:
            key, val = m.group(1), m.group(2).strip()
            if val in (">", ">-", "|", "|-"):
                parts = []
                i += 1
                while i < end and (lines[i].startswith((" ", "\t")) or not lines[i].strip()):
                    parts.append(lines[i].strip())
                    i += 1
                meta[key] = " ".join(p for p in parts if p)
                continue
            meta[key] = val.strip("\"'")
        i += 1
    return meta


def check_plugin(root: str) -> list[dict]:
    out: list[dict] = []
    root = os.path.abspath(root)
    mf = os.path.join(root, "plugin.json")
    if not os.path.isfile(mf):
        return [finding("error", "no-manifest", root, None, "plugin.json is missing.")]
    try:
        manifest = json.loads(_read(mf))
    except (OSError, ValueError) as exc:
        return [finding("error", "bad-manifest", mf, None, f"invalid JSON: {exc}")]
    for k in manifest:
        if k not in PLUGIN_KEYS:
            out.append(finding("error", "unknown-key", mf, None, f"unknown top-level key '{k}' (silently dropped)."))
    name = manifest.get("name", "")
    if not re.fullmatch(r"[a-z0-9]+(?:-[a-z0-9]+)*", name or ""):
        out.append(finding("error", "bad-name", mf, None, f"name '{name}' must be lowercase kebab-case."))
    if not manifest.get("description"):
        out.append(finding("error", "no-description", mf, None, "description is required."))
    logo = manifest.get("logo")
    if logo and (os.path.isabs(logo) or "://" in logo or not os.path.isfile(os.path.join(root, logo))
                 or not logo.lower().endswith((".png", ".svg", ".jpg", ".jpeg", ".webp"))):
        out.append(finding("error", "bad-logo", mf, None, f"logo '{logo}' must be an existing relative image path."))
    prompts = manifest.get("suggestedPrompts", [])
    if len(prompts) > 3:
        out.append(finding("warn", "prompts", mf, None, "more than 3 suggestedPrompts (extras ignored)."))
    rules = os.path.join(root, "rules", "AGENTS.md")
    if os.path.isfile(rules) and _read(rules).lstrip().startswith("---"):
        out.append(finding("error", "rules-frontmatter", rules, 1, "rules/AGENTS.md must have no YAML frontmatter."))
    skills_dir = os.path.join(root, "skills")
    if not os.path.isdir(skills_dir):
        out.append(finding("warn", "no-skills", root, None, "no skills/ directory."))
    else:
        for sd in sorted(os.listdir(skills_dir)):
            sm = os.path.join(skills_dir, sd, "SKILL.md")
            if not os.path.isfile(sm):
                continue
            raw = _read_bytes(sm)
            text = raw.decode("utf-8")
            meta = parse_frontmatter(text)
            if meta is None:
                out.append(finding("error", "skill-frontmatter", sm, 1, "missing YAML frontmatter."))
                continue
            if meta.get("name") != sd:
                out.append(finding("error", "skill-name", sm, 1, f"name '{meta.get('name')}' != directory '{sd}'."))
            desc = meta.get("description", "")
            if not desc:
                out.append(finding("error", "skill-description", sm, 1, "description missing."))
            elif len(desc) > 1024:
                out.append(finding("error", "skill-description", sm, 1, f"description is {len(desc)} chars (> 1024)."))
            nlines = len(text.splitlines())
            if nlines > 220 or len(raw) > 12000:
                out.append(finding("error", "skill-size", sm, None,
                                   f"{nlines} lines / {len(raw)} bytes exceeds 220 lines / 12000 bytes."))
    link_re = re.compile(r"\]\(([^)\s#]+)(?:#[^)]*)?\)")
    for d, _dirs, files in os.walk(root):
        for f in files:
            if not f.endswith(".md"):
                continue
            p = os.path.join(d, f)
            for lm in link_re.finditer(_read(p)):
                target = lm.group(1)
                if re.match(r"^[a-z][a-z0-9+.-]*:", target):
                    continue
                full = os.path.abspath(os.path.join(d, target))
                if os.path.commonpath([root, full]) != root:
                    out.append(finding("error", "link-escape", p, None, f"link '{target}' escapes the plugin directory."))
                elif not os.path.exists(full):
                    out.append(finding("error", "broken-link", p, None, f"link '{target}' does not resolve."))
    return out


def check_blender_script(path: str) -> list[dict]:
    out: list[dict] = []
    try:
        with open(path, encoding="utf-8") as fh:
            src = fh.read()
        tree = ast.parse(src, filename=path)
    except (OSError, SyntaxError, UnicodeDecodeError) as exc:
        return [finding("error", "unreadable", path, getattr(exc, "lineno", None), f"cannot parse: {exc}")]

    docs = _docstring_nodes(tree)
    for n in ast.walk(tree):
        if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docs:
            text, line = n.value, n.lineno
            if HOME_PATH.search(text):
                out.append(finding("error", "hardcoded-path", path, line,
                                   "hardcoded user home path; use $HOME, an env var or an argument."))
            if CLOUD_URL.search(text):
                out.append(finding("error", "cloud-url", path, line,
                                   "s3:// or omniverse:// URL; use local/PVC paths (air-gapped)."))
            if PRIVATE_IP.search(text):
                out.append(finding("error", "hardcoded-ip", path, line,
                                   "bare private IP; parameterize via an env var or argument."))

    has_transform_apply = any(
        isinstance(n, ast.Call) and _call_name(n) == "transform_apply" for n in ast.walk(tree)
    )
    has_collision_proxy = "COL_Collision" in src or bool(re.search(r"collision", src, re.I))
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and _call_name(n) == "usd_export":
            if not has_transform_apply:
                out.append(finding("warn", "blender-no-apply-transform", path, n.lineno,
                                   "usd_export called without transform_apply; apply transforms before export."))
            if not has_collision_proxy:
                out.append(finding("warn", "blender-no-collision-proxy", path, n.lineno,
                                   "usd_export called without COL_Collision or collision proxy hint."))
            for kw in n.keywords:
                if kw.arg == "export_materials" and isinstance(kw.value, ast.Constant) and kw.value.value is False:
                    out.append(finding("warn", "blender-no-materials", path, n.lineno,
                                       "usd_export has export_materials=False; Isaac Sim materials will be missing."))
        if isinstance(n, ast.Assign):
            for tgt in n.targets:
                if isinstance(tgt, ast.Attribute) and tgt.attr == "scale_length":
                    val = n.value
                    if isinstance(val, ast.Constant) and isinstance(val.value, (int, float)) and val.value != 1.0:
                        out.append(finding("warn", "blender-non-meter", path, n.lineno,
                                           f"scale_length={val.value} (!= 1.0); Isaac Sim expects meters (1.0)."))
    return out


# --------------------------------------------------------------------------- CLI
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--script", action="append", default=[], metavar="FILE", help="Python script to check (repeatable)")
    ap.add_argument("--blender-script", action="append", default=[], metavar="FILE",
                    help="Blender bpy Python script to check (repeatable)")
    ap.add_argument("--ros-ws", metavar="DIR", help="ROS 2 workspace or package directory")
    ap.add_argument("--image", metavar="PNG", help="rendered PNG to inspect")
    ap.add_argument("--image-mode", choices=("render", "ui"), default="render",
                    help="image threshold profile: render (3D RTX/Blender) or ui (dark terminal/RViz2)")
    ap.add_argument("--report", action="append", default=[], metavar="FILE.md",
                    help="Markdown report to audit for broken/escaping links, media size, and secrets")
    ap.add_argument("--plugin-dir", metavar="DIR", help="Antigravity plugin directory")
    ap.add_argument("--json", action="store_true", help="JSON output")
    ap.add_argument("--strict", action="store_true", help="treat warnings as failures")
    a = ap.parse_args(argv)
    if not (a.script or a.blender_script or a.ros_ws or a.image or a.report or a.plugin_dir):
        ap.print_usage(sys.stderr)
        print("error: choose at least one of --script/--blender-script/--ros-ws/--image/--report/--plugin-dir",
              file=sys.stderr)
        return 2
    results: list[dict] = []
    for s in a.script:
        if not os.path.isfile(s):
            print(f"error: not a file: {s}", file=sys.stderr)
            return 2
        results += check_script(s)
    for bs in a.blender_script:
        if not os.path.isfile(bs):
            print(f"error: not a file: {bs}", file=sys.stderr)
            return 2
        results += check_blender_script(bs)
    for label, val in (("--ros-ws", a.ros_ws), ("--plugin-dir", a.plugin_dir)):
        if val and not os.path.isdir(val):
            print(f"error: {label} is not a directory: {val}", file=sys.stderr)
            return 2
    if a.image and not os.path.isfile(a.image):
        print(f"error: not a file: {a.image}", file=sys.stderr)
        return 2
    if a.ros_ws:
        results += check_ros_ws(a.ros_ws)
    if a.image:
        results += check_image(a.image, mode=a.image_mode)
    for rp in a.report:
        if not os.path.isfile(rp):
            print(f"error: not a file: {rp}", file=sys.stderr)
            return 2
        results += check_report(rp)
    if a.plugin_dir:
        results += check_plugin(a.plugin_dir)
    errors = sum(1 for r in results if r["severity"] == "error")
    warns = sum(1 for r in results if r["severity"] == "warn")
    if a.json:
        print(json.dumps({"errors": errors, "warnings": warns, "findings": results}, indent=2, ensure_ascii=False))
    else:
        for r in results:
            loc = f"{r['file']}:{r['line']}" if r["line"] else r["file"]
            print(f"[{r['severity'].upper()}] {r['code']} {loc}: {r['message']}")
        print(f"{errors} error(s), {warns} warning(s). Static result: L0-L1 evidence only.")
    return 1 if errors or (a.strict and warns) else 0


if __name__ == "__main__":
    sys.exit(main())
