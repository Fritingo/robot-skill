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
    "launch-isaac-sim", "mig-podman", "docker", "podman", "podman-prune-safe", "browser",
    "supervisorctl", "tenant-gpu-status", "ros2", "colcon", "nvidia-smi", "vulkaninfo",
    "websocat", "blender", "blender-mcp-launch", "mcp-for-blender", "node", "uv", "uvx", "ffmpeg",
]
ISAAC_RO = "/opt/isaac-sim"
ISAAC_RO_FALLBACK = "/mnt/shared/isaac-sim-6.2"
ASSETS_RO = "/opt/isaac-assets"
ASSETS_RO_FALLBACKS = ("/opt/isaac-sim-assets", "/mnt/shared/isaac-sim-assets")
SKILLS_RO = "/opt/robot-skills"
FASTDDS_LOCALHOST_XML = "/etc/ros/fastdds-localhost.xml"
FASTDDS_SHM_XML = "/etc/ros/fastdds-shm.xml"
LEGACY_FASTDDS_XML = "/etc/ros/fastdds.xml"
CYCLONE_XML = "/etc/ros/cyclonedds.xml"
REGISTRIES_CONF = "/etc/containers/registries.conf"
STORAGE_CONF = "/etc/containers/storage.conf"
XRDP_DYNAMIC_KEY = "/run/user/1000/xrdp/key.pem"
XRDP_STATIC_KEY = "/etc/xrdp/key.pem"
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
    "rdp_ws": 3390,
}
PORT_ENV_OVERRIDES = {
    "isaac_remote": "ISAAC_SIM_API_PORT",
    "blender_mcp": "BLENDER_MCP_PORT",
    "selkies": "SELKIES_PORT",
    "ssh": "SSH_PORT",
    "ssh_ws": "SSH_WS_PORT",
    "xrdp": "XRDP_PORT",
    "rdp_ws": "XRDP_WS_PORT",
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
    if total_mb >= 20000:
        return "24gb"
    if total_mb >= 12000:
        return "16gb"
    return "sub-12gb"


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


def _resolve_port(env: Mapping[str, str], name: str, default: int) -> int:
    env_key = PORT_ENV_OVERRIDES.get(name)
    raw = env.get(env_key) if env_key else None
    if raw:
        try:
            val = int(raw)
            if 1 <= val <= 65535:
                return val
        except ValueError:
            pass
    return default


def _file_mode_octal(path: str) -> str | None:
    try:
        return oct(os.stat(path).st_mode & 0o777)[2:]
    except OSError:
        return None


def _unescape_mount_field(val: str) -> str:
    return val.replace("\\040", " ").replace("\\011", "\t").replace("\\012", "\n").replace("\\134", "\\")


def _inspect_containers_mount(target_path: str, fs_root: str = "") -> dict:
    """Detect the backing mount for /home/dev/.local/share/containers (local-pvc, emptyDir, nfs, etc.)."""
    info: dict = {
        "mount_point": None,
        "fstype": None,
        "backing_mode": "unknown",
        "dedicated_mount": False,
        "persistent": None,
    }
    norm_target = os.path.normpath(target_path)
    entries: list[tuple[str, str, str | None]] = []  # (mount_point, fstype, mount_root)
    mountinfo_path = _p(fs_root, "/proc/self/mountinfo")
    mounts_path = _p(fs_root, "/proc/mounts")
    if os.path.isfile(mountinfo_path):
        try:
            with open(mountinfo_path, encoding="utf-8", errors="replace") as fh:
                for ln in fh:
                    if " - " not in ln:
                        continue
                    left, right = ln.split(" - ", 1)
                    lparts = left.split()
                    rparts = right.split()
                    if len(lparts) >= 5 and len(rparts) >= 1:
                        mroot = _unescape_mount_field(lparts[3])
                        mpoint = os.path.normpath(_unescape_mount_field(lparts[4]))
                        fstype = rparts[0]
                        entries.append((mpoint, fstype, mroot))
        except OSError:
            pass
    elif os.path.isfile(mounts_path):
        try:
            with open(mounts_path, encoding="utf-8", errors="replace") as fh:
                for ln in fh:
                    parts = ln.split()
                    if len(parts) >= 3:
                        mpoint = os.path.normpath(_unescape_mount_field(parts[1]))
                        entries.append((mpoint, parts[2], None))
        except OSError:
            pass

    best: tuple[str, str, str | None] | None = None
    for mpoint, fstype, mroot in entries:
        if norm_target == mpoint or (
            mpoint == "/" or norm_target.startswith(mpoint.rstrip("/") + "/")
        ):
            if best is None or len(mpoint) > len(best[0]):
                best = (mpoint, fstype, mroot)
    if best is None:
        return info

    mpoint, fstype, mroot = best
    dedicated = mpoint == norm_target
    fs_low = fstype.lower()
    mr_low = (mroot or "").lower()
    if fs_low.startswith("nfs"):
        mode, persistent = "nfs", None
    elif dedicated:
        if "empty-dir" in mr_low or "emptydir" in mr_low:
            mode, persistent = "emptyDir", False
        elif "robot-local-path" in mr_low or "local-path" in mr_low or "pvc-" in mr_low:
            mode, persistent = "local-pvc", True
        elif fs_low in ("ext4", "xfs", "btrfs"):
            mode, persistent = "local-disk", None
        else:
            mode, persistent = "other", None
    else:
        mode, persistent = "inherited", None

    info.update(
        mount_point=mpoint,
        fstype=fstype,
        backing_mode=mode,
        dedicated_mount=dedicated,
        persistent=persistent,
    )
    return info


def _check_b3_storage_conf(path: str) -> dict:
    info: dict = {"path": STORAGE_CONF, "exists": os.path.isfile(path), "b3_overlay": False}
    if not info["exists"]:
        return info
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            txt = fh.read()
        info["b3_overlay"] = (
            'driver = "overlay"' in txt
            and "/run/user/1000/containers" in txt
            and ".local/share/containers/storage" in txt
        )
    except OSError:
        pass
    return info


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
        user = env.get("USER") or getpass.getuser()
    except Exception:  # noqa: BLE001 - best effort
        user = env.get("USER", "unknown")
    uid = os.getuid() if hasattr(os, "getuid") else None
    home_dir = env.get("HOME") or os.path.join("/home", "dev")
    pod = (
        tools["launch-isaac-sim"]
        or os.path.isdir(_p(fs_root, ISAAC_RO))
        or os.path.isdir(_p(fs_root, ISAAC_RO_FALLBACK))
        or os.path.isdir(_p(fs_root, SKILLS_RO))
        or os.path.isdir(_p(fs_root, ASSETS_RO))
    )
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
    selkies_https = env.get("SELKIES_ENABLE_HTTPS")
    sa_token_present = os.path.exists(_p(fs_root, K8S_SA_TOKEN))
    xrdp_static_key_present = os.path.exists(_p(fs_root, XRDP_STATIC_KEY))
    xrdp_dyn_key_path = _p(fs_root, XRDP_DYNAMIC_KEY)
    xrdp_dyn_key_exists = os.path.isfile(xrdp_dyn_key_path)
    xrdp_dyn_key_mode = _file_mode_octal(xrdp_dyn_key_path) if xrdp_dyn_key_exists else None
    environment = {
        "platform": platform.platform(), "user": user, "uid": uid, "home": home_dir,
        "fixed_dev_account": (user == "dev" and uid == 1000 and home_dir == os.path.join("/home", "dev")),
        "display": env.get("DISPLAY"),
        "xauthority": env.get("XAUTHORITY"),
        "xdg_runtime_dir": env.get("XDG_RUNTIME_DIR"),
        "selkies_mode": env.get("SELKIES_MODE"),
        "selkies_enable_https": selkies_https,
        "cmake_parallel": env.get("CMAKE_BUILD_PARALLEL_LEVEL"), "makeflags": env.get("MAKEFLAGS"),
        "buildah_isolation": env.get("BUILDAH_ISOLATION"),
        "docker_host": docker_host,
        "podman_sock": podman_sock_path,
        "podman_sock_exists": podman_sock_exists,
        "single_uid_mode": single_uid_mode,
        "tun_device_present": tun_device_present,
        "selkies_enable_interposers": selkies_interposers,
        "sa_token_present": sa_token_present,
        "xrdp_static_key_present": xrdp_static_key_present,
        "xrdp_dynamic_key": {"path": XRDP_DYNAMIC_KEY, "exists": xrdp_dyn_key_exists, "mode": xrdp_dyn_key_mode},
        "is_robot_infra_pod": bool(pod),
    }
    if not pod:
        issue("warn", "not_robot_infra_pod",
              "launch-isaac-sim, /opt/isaac-sim, /opt/isaac-assets and /opt/robot-skills not found; not a robot-infra Pod.",
              "Run inside the Pod (SSH over Ingress or the Selkies XFCE4 terminal), or treat results as partial.")
    if sa_token_present:
        issue("warn", "k8s_sa_token_present",
              f"{K8S_SA_TOKEN} is mounted; multi-tenant pods should set automountServiceAccountToken: false.",
              "Set automountServiceAccountToken: false in charts/robot-workspace/templates/deployment.yaml.")
    if "selkies" in ld_preload.lower() or "interposer" in ld_preload.lower() or (
        selkies_interposers is not None and selkies_interposers.lower() in ("true", "1", "yes")
    ):
        issue("warn", "selkies_interposers_enabled",
              "Selkies LD_PRELOAD interposers appear enabled; this can break Isaac Sim / Blender.",
              "Set SELKIES_ENABLE_INTERPOSERS=false and unset Selkies LD_PRELOAD interposers.")
    if selkies_https is not None and selkies_https.lower() in ("true", "1", "yes"):
        issue("warn", "selkies_https_enabled",
              f"SELKIES_ENABLE_HTTPS={selkies_https}; robot-infra v3.0 is pure Air-Gap HTTP-only.",
              "Set SELKIES_ENABLE_HTTPS=false (supports WebSockets jpeg fallback and WebRTC udpMuxPort).")
    if xrdp_static_key_present:
        issue("warn", "static_xrdp_key_present",
              f"Static {XRDP_STATIC_KEY} detected; v3.0 generates dynamic per-Pod TLS keys at startup.",
              f"Remove static /etc/xrdp/{{key,cert}}.pem and use dynamic {XRDP_DYNAMIC_KEY} (mode 600).")
    if xrdp_dyn_key_exists and xrdp_dyn_key_mode != "600":
        issue("warn", "xrdp_key_permissions",
              f"{XRDP_DYNAMIC_KEY} has permissions {xrdp_dyn_key_mode} (expected 600).",
              f"chmod 600 {XRDP_DYNAMIC_KEY}.")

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

    # --- Storage (B3 + NAS 7-Mount Layout) ---------------------------------------------------
    isaac_path = ISAAC_RO if os.path.isdir(_p(fs_root, ISAAC_RO)) or not os.path.isdir(_p(fs_root, ISAAC_RO_FALLBACK)) else ISAAC_RO_FALLBACK
    assets_path = ASSETS_RO
    if not os.path.isdir(_p(fs_root, ASSETS_RO)):
        for fb in ASSETS_RO_FALLBACKS:
            if os.path.isdir(_p(fs_root, fb)):
                assets_path = fb
                break
    iroot, aroot, sroot = _p(fs_root, isaac_path), _p(fs_root, assets_path), _p(fs_root, SKILLS_RO)
    user_root = env.get("ISAAC_USER_ROOT") or os.path.join(home_dir, ".isaac-sim-6.2")
    containers_dir = os.path.join(home_dir, ".local", "share", "containers")
    cache_dir = os.path.join(home_dir, ".cache")
    ssh_host_keys_dir = os.path.join(home_dir, ".ssh", "host_keys")
    run_user_dir = "/run/user/1000"
    storage = {
        "isaac_sim": {"path": isaac_path, "exists": os.path.isdir(iroot),
                      "isaac_sim_sh": os.path.isfile(os.path.join(iroot, "isaac-sim.sh")),
                      "portable_txt": os.path.isfile(os.path.join(iroot, "kit", "portable.txt")),
                      "writable": _writable(iroot)},
        "assets": {"path": assets_path, "exists": os.path.isdir(aroot),
                   "has_isaac_dir": os.path.isdir(os.path.join(aroot, "Isaac")),
                   "has_nvidia_dir": os.path.isdir(os.path.join(aroot, "NVIDIA")),
                   "asset_root_env": env.get("ISAACSIM_ASSET_ROOT")},
        "robot_skills": {"path": SKILLS_RO, "exists": os.path.isdir(sroot),
                         "writable": _writable(sroot),
                         "robot_skill_dir_env": env.get("ROBOT_SKILL_DIR")},
        "isaac_user_root": {"path": user_root, "writable": _writable(_p(fs_root, user_root))
                            or _writable(user_root)},
        "containers_dir": {
            "path": containers_dir,
            "exists": os.path.isdir(_p(fs_root, containers_dir)) or os.path.isdir(containers_dir),
            **_inspect_containers_mount(containers_dir, fs_root),
        },
        "cache_dir": {"path": cache_dir,
                      "exists": os.path.isdir(_p(fs_root, cache_dir)) or os.path.isdir(cache_dir),
                      "ephemeral_note": "10Gi B3 emptyDir wiped on Pod restart; use ~/.local/curobo_cache for persistent JIT caches"},
        "ssh_host_keys": {"path": ssh_host_keys_dir,
                          "exists": os.path.isdir(_p(fs_root, ssh_host_keys_dir)) or os.path.isdir(ssh_host_keys_dir)},
        "run_user_dir": {"path": run_user_dir, "exists": os.path.isdir(_p(fs_root, run_user_dir))},
        "registries_conf": {"path": REGISTRIES_CONF, "exists": os.path.isfile(_p(fs_root, REGISTRIES_CONF))},
        "storage_conf": _check_b3_storage_conf(_p(fs_root, STORAGE_CONF)),
        "dev_shm": shm_stats(_p(fs_root, "/dev/shm")),
    }
    if storage["isaac_sim"]["exists"] and not storage["isaac_sim"]["isaac_sim_sh"]:
        issue("error", "isaac_missing_launcher", f"{isaac_path} exists but isaac-sim.sh is missing.",
              "Check the optional shared /opt/isaac-sim ROX PVC mount.")
    if storage["isaac_sim"]["writable"]:
        issue("warn", "isaac_ro_writable", f"{isaac_path} is writable; it should be a read-only ROX PVC.",
              "Do not write there; confirm readOnly: true on the PVC mount.")
    if storage["isaac_sim"]["portable_txt"]:
        issue("warn", "portable_txt", "kit/portable.txt present: standalone scripts must pass --portable-root.",
              "Use launch-isaac-sim, or pass --portable-root $ISAAC_KIT_PORTABLE_ROOT in SimulationApp extra_args.")
    if storage["assets"]["exists"] and not (storage["assets"]["has_isaac_dir"] and storage["assets"]["has_nvidia_dir"]):
        issue("warn", "assets_incomplete", "Asset root lacks Isaac/ or NVIDIA/.",
              "Point ISAACSIM_ASSET_ROOT at the versioned root (e.g. /opt/isaac-assets) that contains both.")
    if pod and not storage["assets"]["exists"] and not env.get("ISAACSIM_ASSET_ROOT"):
        issue("warn", "no_assets", "No offline asset pack (/opt/isaac-assets) and no ISAACSIM_ASSET_ROOT; loads will try the network.",
              "Mount isaac-assets-rox at /opt/isaac-assets or set ISAACSIM_ASSET_ROOT.")
    if pod and storage["robot_skills"]["writable"]:
        issue("warn", "robot_skills_ro_writable", f"{SKILLS_RO} is writable; it should be a read-only ROX PVC.",
              "Confirm robot-skills-rox is mounted with readOnly: true.")
    if pod and not storage["isaac_user_root"]["writable"]:
        issue("warn", "user_root_unwritable", f"{user_root} is not writable yet (created on first launch).",
              "Check /home/dev NAS PVC ownership (UID/GID 1000, fsGroup 1000, OnRootMismatch).")
    if storage["containers_dir"].get("backing_mode") == "nfs":
        issue("error", "containers_dir_on_nfs",
              f"{containers_dir} is backed by NFS ({storage['containers_dir'].get('fstype')}); Rootless Podman overlay on NFS is forbidden.",
              "Mount a node-local robot-local-path PVC (default, 60Gi ext4/xfs) or legacy B3 emptyDir at /home/dev/.local/share/containers.")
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
    fastdds_profile = env.get("ROS_FASTDDS_PROFILE", "localhost")
    legacy_fastdds_present = os.path.isfile(_p(fs_root, LEGACY_FASTDDS_XML))
    fastdds_shm_present = os.path.isfile(_p(fs_root, FASTDDS_SHM_XML))
    ros2 = {
        "ros_distro": env.get("ROS_DISTRO"), "rmw": env.get("RMW_IMPLEMENTATION"),
        "discovery_range": env.get("ROS_AUTOMATIC_DISCOVERY_RANGE"),
        "fastdds_profile": fastdds_profile,
        "fastdds_localhost_xml": os.path.isfile(_p(fs_root, FASTDDS_LOCALHOST_XML)),
        "fastdds_shm_xml": fastdds_shm_present,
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
              "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST is legacy; v3.0 Pod uses SUBNET with fastdds-localhost.xml.",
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
    if fastdds_profile == "shm" and not fastdds_shm_present:
        issue("warn", "no_fastdds_shm_xml",
              f"ROS_FASTDDS_PROFILE=shm set but {FASTDDS_SHM_XML} not found.",
              f"Use default ROS_FASTDDS_PROFILE=localhost ({FASTDDS_LOCALHOST_XML}) or ensure {FASTDDS_SHM_XML} is installed.")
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

    ports = {}
    for name, default_port in SERVICE_PORTS.items():
        port = _resolve_port(env, name, default_port)
        ports[name] = {"host": "127.0.0.1", "port": port, "open": probe_remote("127.0.0.1", port)}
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
            "isaac_remote": {"host": "127.0.0.1", "port": ports["isaac_remote"]["port"], "open": remote_open},
            "blender_mcp": {"host": "127.0.0.1", "port": ports["blender_mcp"]["port"], "open": blender_mcp_open},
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
