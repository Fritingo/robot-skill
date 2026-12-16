#!/usr/bin/env python3
"""Read-only environment preflight for the Fritingo/robot-infra Pod.

Reports tools, GPU/MIG, Vulkan, PVCs, /dev/shm, ROS 2 environment, ros-bridge state and the
Isaac Sim python_server port as JSON. Python 3.10+ standard library only. Never modifies anything.

Exit codes: 0 no error-level issue, 1 at least one error-level issue.
"""
from __future__ import annotations

import argparse
import getpass
import glob
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
from typing import Callable, Mapping

TOOLS = [
    "launch-isaac-sim", "mig-podman", "docker", "podman-prune-safe", "browser",
    "supervisorctl", "ros2", "colcon", "nvidia-smi", "vulkaninfo", "websocat",
    "blender", "blender-mcp-launch", "mcp-for-blender", "node", "uv", "uvx", "ffmpeg",
]
ISAAC_RO = "/opt/isaac-sim"
ISAAC_RO_FALLBACK = "/mnt/shared/isaac-sim-6.2"
ASSETS_RO = "/opt/isaac-sim-assets"
ASSETS_RO_FALLBACK = "/mnt/shared/isaac-sim-assets"
FASTDDS_LOCALHOST_XML = "/etc/ros/fastdds-localhost.xml"
LEGACY_FASTDDS_XML = "/etc/ros/fastdds.xml"
CYCLONE_XML = "/etc/ros/cyclonedds.xml"
K8S_SA_TOKEN = "/var/run/secrets/kubernetes.io/serviceaccount/token"
REMOTE_PORT = 8226
BLENDER_MCP_PORT = 9876
SERVICE_PORTS = {
    "isaac_remote": 8226,
    "blender_mcp": 9876,
    "selkies": 8080,
    "ssh": 2222,
    "ssh_ws": 2223,
    "xrdp": 3389,
    "xrdp_ws": 3390,
}

Runner = Callable[[list[str], float], tuple[int, str]]


def default_runner(cmd: list[str], timeout: float) -> tuple[int, str]:
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
        return proc.returncode, (proc.stdout or "") + (proc.stderr or "")
    except (OSError, subprocess.SubprocessError) as exc:
        return 127, str(exc)


def _p(root: str, path: str) -> str:
    """Resolve an absolute path under an optional fake filesystem root (for tests)."""
    return os.path.join(root, path.lstrip("/")) if root else path


def _writable(path: str) -> bool:
    return os.path.isdir(path) and os.access(path, os.W_OK)


def tier_for_mb(total_mb: int | None) -> str | None:
    if not total_mb:
        return None
    if total_mb >= 80000:
        return "96gb"
    if total_mb >= 40000:
        return "48gb"
    return "24gb"


def parse_nvidia_smi(list_out: str, mem_out: str) -> dict:
    devices = [ln.strip() for ln in list_out.splitlines() if ln.strip().startswith(("GPU", "MIG"))]
    total = used = free = None
    for ln in mem_out.splitlines():
        parts = [x.strip().split()[0] for x in ln.split(",") if x.strip()]
        if len(parts) >= 3 and all(x.isdigit() for x in parts[:3]):
            total, used, free = (int(parts[0]), int(parts[1]), int(parts[2]))
            break
    return {"devices": devices, "total_mb": total, "used_mb": used, "free_mb": free,
            "tier": tier_for_mb(total), "has_gfx_hint": any("gfx" in d.lower() for d in devices)}


def vulkan_has_nvidia(text: str) -> bool:
    return any("devicename" in ln.lower() and "nvidia" in ln.lower() for ln in text.splitlines())


def tcp_open(host: str, port: int, timeout: float = 0.5) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def shm_stats(shm_dir: str) -> dict:
    out: dict = {"path": shm_dir, "exists": os.path.isdir(shm_dir)}
    if out["exists"]:
        try:
            du = shutil.disk_usage(shm_dir)
            out.update(total_mb=du.total // 2**20, used_mb=du.used // 2**20, free_mb=du.free // 2**20)
        except OSError:
            pass
        out["carb_files"] = len(glob.glob(os.path.join(shm_dir, "carb-*")))
    return out


def collect_preflight(env: Mapping[str, str] | None = None, fs_root: str = "",
                      runner: Runner | None = None, which: Callable[[str], str | None] | None = None,
                      probe_remote: Callable[[str, int], bool] | None = None) -> dict:
    env = dict(os.environ if env is None else env)
    runner = runner or default_runner
    which = which or shutil.which
    probe_remote = probe_remote or tcp_open
    issues: list[dict] = []
    actions: list[str] = []

    def issue(sev: str, code: str, msg: str, fix: str) -> None:
        issues.append({"severity": sev, "code": code, "message": msg, "fix": fix})

    tools = {t: bool(which(t)) for t in TOOLS}
    try:
        user = getpass.getuser()
    except Exception:  # noqa: BLE001 - best effort
        user = env.get("USER", "unknown")
    uid = os.getuid() if hasattr(os, "getuid") else None
    pod = tools["launch-isaac-sim"] or os.path.isdir(_p(fs_root, ISAAC_RO)) or os.path.isdir(_p(fs_root, ISAAC_RO_FALLBACK))
    docker_host = env.get("DOCKER_HOST")
    podman_sock_path = f"/run/user/{uid}/podman.sock" if uid is not None else None
    if docker_host and docker_host.startswith("unix://"):
        podman_sock_path = docker_host[len("unix://"):]
    podman_sock_exists = bool(podman_sock_path and os.path.exists(_p(fs_root, podman_sock_path)))
    subuid_path = _p(fs_root, "/etc/subuid")
    try:
        with open(subuid_path, encoding="utf-8") as fh:
            single_uid_mode = not any(
                line.strip() and not line.lstrip().startswith("#") for line in fh
            )
    except OSError:
        single_uid_mode = True
    tun_device_present = os.path.exists(_p(fs_root, "/dev/net/tun"))
    ld_preload = env.get("LD_PRELOAD", "")
    selkies_interposers = env.get("SELKIES_ENABLE_INTERPOSERS")
    sa_token_present = os.path.exists(_p(fs_root, K8S_SA_TOKEN))
    environment = {
        "platform": platform.platform(), "user": user, "uid": uid,
        "wayland_display": env.get("WAYLAND_DISPLAY"),
        "display": env.get("DISPLAY"),
        "cmake_parallel": env.get("CMAKE_BUILD_PARALLEL_LEVEL"), "makeflags": env.get("MAKEFLAGS"),
        "buildah_isolation": env.get("BUILDAH_ISOLATION"),
        "docker_host": docker_host,
        "podman_sock": podman_sock_path,
        "podman_sock_exists": podman_sock_exists,
        "single_uid_mode": single_uid_mode,
        "tun_device_present": tun_device_present,
        "selkies_enable_interposers": selkies_interposers,
        "sa_token_present": sa_token_present,
        "is_robot_infra_pod": bool(pod),
    }
    if not pod:
        issue("warn", "not_robot_infra_pod",
              "launch-isaac-sim and /opt/isaac-sim not found; this does not look like a robot-infra Pod.",
              "Run inside the Pod (ssh over Ingress or the Selkies terminal), or treat results as partial.")
    if sa_token_present:
        issue("warn", "k8s_sa_token_present",
              f"{K8S_SA_TOKEN} is mounted; multi-tenant pods should set automountServiceAccountToken: false.",
              "Set automountServiceAccountToken: false in the Pod/Chart security context.")
    if "selkies" in ld_preload.lower() or "interposer" in ld_preload.lower() or (
        selkies_interposers is not None and selkies_interposers.lower() in ("true", "1", "yes")
    ):
        issue("warn", "selkies_interposers_enabled",
              "Selkies LD_PRELOAD interposers appear enabled; this can break Isaac Sim / Blender.",
              "Set SELKIES_ENABLE_INTERPOSERS=false and unset Selkies LD_PRELOAD interposers.")

    # --- GPU ---------------------------------------------------------------------------------
    gpu: dict = {"nvidia_smi": tools["nvidia-smi"]}
    if tools["nvidia-smi"]:
        _, lst = runner(["nvidia-smi", "-L"], 8)
        _, mem = runner(["nvidia-smi", "--query-gpu=memory.total,memory.used,memory.free",
                         "--format=csv,noheader,nounits"], 8)
        gpu.update(parse_nvidia_smi(lst, mem))
        if not gpu["devices"]:
            issue("error", "no_gpu", "nvidia-smi lists no GPU or MIG device.",
                  "The Pod did not receive a MIG slice; ask the operator to check the nvidia.com/mig-*.gfx request.")
    elif pod:
        issue("error", "no_nvidia_smi", "nvidia-smi is missing.", "GPU driver files are not injected into the Pod.")
    if tools["vulkaninfo"]:
        _, vk = runner(["vulkaninfo", "--summary"], 15)
        gpu["vulkan_nvidia"] = vulkan_has_nvidia(vk)
        if not gpu["vulkan_nvidia"]:
            issue("error", "no_vulkan_nvidia", "Vulkan reports no NVIDIA device; Isaac Sim cannot render.",
                  "Need a +gfx MIG profile and NVIDIA_DRIVER_CAPABILITIES=all. Do not just set ISAAC_SKIP_PREFLIGHT=1.")
    gpu["vk_driver_files"] = env.get("VK_DRIVER_FILES") or env.get("VK_ICD_FILENAMES")

    # --- Storage -----------------------------------------------------------------------------
    isaac_path = ISAAC_RO if os.path.isdir(_p(fs_root, ISAAC_RO)) or not os.path.isdir(_p(fs_root, ISAAC_RO_FALLBACK)) else ISAAC_RO_FALLBACK
    assets_path = ASSETS_RO if os.path.isdir(_p(fs_root, ASSETS_RO)) or not os.path.isdir(_p(fs_root, ASSETS_RO_FALLBACK)) else ASSETS_RO_FALLBACK
    iroot, aroot = _p(fs_root, isaac_path), _p(fs_root, assets_path)
    user_root = env.get("ISAAC_USER_ROOT") or os.path.join(env.get("HOME", ""), ".isaac-sim-6.2")
    storage = {
        "isaac_sim": {"path": ISAAC_RO, "exists": os.path.isdir(iroot),
                      "isaac_sim_sh": os.path.isfile(os.path.join(iroot, "isaac-sim.sh")),
                      "portable_txt": os.path.isfile(os.path.join(iroot, "kit", "portable.txt")),
                      "writable": _writable(iroot)},
        "assets": {"path": ASSETS_RO, "exists": os.path.isdir(aroot),
                   "has_isaac_dir": os.path.isdir(os.path.join(aroot, "Isaac")),
                   "has_nvidia_dir": os.path.isdir(os.path.join(aroot, "NVIDIA")),
                   "asset_root_env": env.get("ISAACSIM_ASSET_ROOT")},
        "isaac_user_root": {"path": user_root, "writable": _writable(_p(fs_root, user_root))
                            or _writable(user_root)},
        "dev_shm": shm_stats(_p(fs_root, "/dev/shm")),
    }
    if storage["isaac_sim"]["exists"] and not storage["isaac_sim"]["isaac_sim_sh"]:
        issue("error", "isaac_missing_launcher", "/opt/isaac-sim exists but isaac-sim.sh is missing.",
              "Check the shared-isaac-sim PVC mount.")
    if storage["isaac_sim"]["writable"]:
        issue("warn", "isaac_ro_writable", "/opt/isaac-sim is writable; it should be a read-only PVC.",
              "Do not write there; confirm the mount is read-only.")
    if storage["isaac_sim"]["portable_txt"]:
        issue("warn", "portable_txt", "kit/portable.txt present: standalone scripts must pass --portable-root.",
              "Use launch-isaac-sim, or pass --portable-root $ISAAC_KIT_PORTABLE_ROOT in SimulationApp extra_args.")
    if storage["assets"]["exists"] and not (storage["assets"]["has_isaac_dir"] and storage["assets"]["has_nvidia_dir"]):
        issue("warn", "assets_incomplete", "Asset root lacks Isaac/ or NVIDIA/.",
              "Point ISAACSIM_ASSET_ROOT at the versioned root that contains both.")
    if pod and not storage["assets"]["exists"] and not env.get("ISAACSIM_ASSET_ROOT"):
        issue("warn", "no_assets", "No offline asset pack and no ISAACSIM_ASSET_ROOT; loads will try the network.",
              "Mount isaac-sim-assets or set ISAACSIM_ASSET_ROOT.")
    if pod and not storage["isaac_user_root"]["writable"]:
        issue("warn", "user_root_unwritable", f"{user_root} is not writable yet (created on first launch).",
              "Check /home/ubuntu PVC ownership (fsGroup 1000).")
    shm = storage["dev_shm"]
    if shm.get("total_mb") and shm["free_mb"] < 0.1 * shm["total_mb"]:
        issue("error", "shm_full", f"/dev/shm has only {shm['free_mb']} MB free.",
              "Stop Isaac Sim, then remove your own stale /dev/shm/carb-* segments.")
    if shm.get("carb_files", 0) > 0:
        issue("warn", "stale_carb_shm", f"{shm['carb_files']} /dev/shm/carb-* entries present.",
              "If no Kit process runs (pgrep -af kit/kit), remove your own stale files before relaunch.")

    # --- ROS 2 -------------------------------------------------------------------------------
    state_dir = env.get("STATE_DIR") or f"/tmp/ros-bridge-{user}"
    meta_path = _p(fs_root, os.path.join(state_dir, "meta.env"))
    bridge_meta: dict = {}
    if os.path.isfile(meta_path):
        try:
            with open(meta_path, encoding="utf-8") as fh:
                for ln in fh:
                    if "=" in ln:
                        k, v = ln.strip().split("=", 1)
                        bridge_meta[k] = v
        except OSError:
            pass
    fastrtps_file = env.get("FASTRTPS_DEFAULT_PROFILES_FILE")
    fastdds_file = env.get("FASTDDS_DEFAULT_PROFILES_FILE")
    legacy_fastdds_present = os.path.isfile(_p(fs_root, LEGACY_FASTDDS_XML))
    ros2 = {
        "ros_distro": env.get("ROS_DISTRO"), "rmw": env.get("RMW_IMPLEMENTATION"),
        "discovery_range": env.get("ROS_AUTOMATIC_DISCOVERY_RANGE"),
        "fastdds_localhost_xml": os.path.isfile(_p(fs_root, FASTDDS_LOCALHOST_XML)),
        "legacy_fastdds_xml": legacy_fastdds_present,
        "fastrtps_default_profiles_file": fastrtps_file,
        "fastdds_default_profiles_file": fastdds_file,
        "cyclonedds_uri": env.get("CYCLONEDDS_URI"),
        "cyclonedds_xml": os.path.isfile(_p(fs_root, CYCLONE_XML)),
        "ros_domain_id": env.get("ROS_DOMAIN_ID"),
        "ament_prefix_path_set": bool(env.get("AMENT_PREFIX_PATH")),
        "hub_endpoint_set": bool(env.get("ROS_BRIDGE_HUB_ENDPOINT") or env.get("ROS_BRIDGE_HUB_WSS_URL")),
        "ros_bridge_meta": bridge_meta,
    }
    if tools["ros2"] and not ros2["ament_prefix_path_set"]:
        issue("warn", "ros_not_sourced", "ros2 is on PATH but AMENT_PREFIX_PATH is empty.",
              "source /opt/ros/jazzy/setup.bash (and your overlay) before launching Isaac Sim.")
    if pod and ros2["ros_distro"] not in (None, "jazzy"):
        issue("warn", "unexpected_distro", f"ROS_DISTRO={ros2['ros_distro']}; the image provides jazzy.",
              "Do not mix distros with Isaac's bundled libs.")
    if pod and ros2["rmw"] not in (None, "rmw_fastrtps_cpp", "rmw_cyclonedds_cpp", "rmw_zenoh_cpp"):
        issue("warn", "unexpected_rmw", f"RMW_IMPLEMENTATION={ros2['rmw']}.",
              "robot-infra defaults to rmw_fastrtps_cpp (or rmw_cyclonedds_cpp / rmw_zenoh_cpp).")
    if ros2["discovery_range"] == "LOCALHOST":
        issue("warn", "legacy_discovery_localhost",
              "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST is legacy; minimal Pod uses SUBNET with fastdds-localhost.xml.",
              "Set ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET.")
    elif pod and ros2["discovery_range"] not in (None, "SUBNET"):
        issue("warn", "unexpected_discovery_range",
              f"ROS_AUTOMATIC_DISCOVERY_RANGE={ros2['discovery_range']}; expected SUBNET.",
              "Set ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET.")
    if legacy_fastdds_present or fastrtps_file == LEGACY_FASTDDS_XML or fastdds_file == LEGACY_FASTDDS_XML:
        issue("warn", "legacy_fastdds_xml",
              f"Legacy {LEGACY_FASTDDS_XML} detected; use {FASTDDS_LOCALHOST_XML} (127.0.0.1 UDPv4-only without SHM).",
              f"Point FASTRTPS_DEFAULT_PROFILES_FILE and FASTDDS_DEFAULT_PROFILES_FILE to {FASTDDS_LOCALHOST_XML}.")
    if pod and ros2["rmw"] in (None, "rmw_fastrtps_cpp") and not ros2["fastdds_localhost_xml"]:
        issue("warn", "no_fastdds_localhost_xml", f"{FASTDDS_LOCALHOST_XML} not found.",
              "Image config missing; FastDDS may use multicast or SHM on a pod NIC.")
    if pod and ros2["rmw"] == "rmw_cyclonedds_cpp" and not ros2["cyclonedds_xml"]:
        issue("warn", "no_cyclone_xml", f"{CYCLONE_XML} not found.",
              "Image config missing; DDS may use multicast on a pod NIC.")
    if not ros2["ros_domain_id"]:
        issue("warn", "no_domain_id", "ROS_DOMAIN_ID is unset (defaults to 0).", "Set the per-user unique ROS_DOMAIN_ID.")
    if env.get("CMAKE_BUILD_PARALLEL_LEVEL") not in (None, "", "4") and pod:
        issue("warn", "parallel_level", f"CMAKE_BUILD_PARALLEL_LEVEL={env['CMAKE_BUILD_PARALLEL_LEVEL']}.",
              "robot-infra caps builds at 4 to protect desktop streaming.")
    mode = bridge_meta.get("MODE")
    if mode in ("connect", "hub"):
        issue("warn", "bridge_active_peer", f"ros-bridge is in {mode} mode (target {bridge_meta.get('TARGET', '?')}).",
              "Command topics may reach another Pod or robot; check ALLOW before any motion.")

    ports = {name: {"host": "127.0.0.1", "port": port, "open": probe_remote("127.0.0.1", port)}
             for name, port in SERVICE_PORTS.items()}
    remote_open = ports["isaac_remote"]["open"]
    blender_mcp_open = ports["blender_mcp"]["open"]
    if remote_open:
        actions.append("python3 isaac_remote_client.py health")
    elif pod:
        actions.append("launch-isaac-sim --headless --enable isaacsim.code_editor.python_server")

    errors = [i for i in issues if i["severity"] == "error"]
    if errors:
        actions.insert(0, "Fix the error-level issues above before running Isaac Sim.")
    elif pod:
        actions.append("ISAAC_SKIP_PREFLIGHT=1 ISAAC_DRY_RUN=1 launch-isaac-sim --headless")
    return {"environment": environment, "tools": tools, "gpu": gpu, "storage": storage, "ros2": ros2,
            "ports": ports,
            "isaac_remote": {"host": "127.0.0.1", "port": REMOTE_PORT, "open": remote_open},
            "blender_mcp": {"host": "127.0.0.1", "port": BLENDER_MCP_PORT, "open": blender_mcp_open},
            "issues": issues, "next_actions": actions}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Read-only robot-infra Pod preflight (JSON).")
    ap.add_argument("--pretty", action="store_true", help="indent JSON output")
    ap.add_argument("--json", action="store_true", help="JSON output (default)")
    args = ap.parse_args(argv)
    report = collect_preflight()
    print(json.dumps(report, indent=2 if args.pretty else None, ensure_ascii=False))
    return 1 if any(i["severity"] == "error" for i in report["issues"]) else 0


if __name__ == "__main__":
    sys.exit(main())
