# robot-infra v4 Pod runtime reference

Source of truth: `github.com/Fritingo/robot-infra` (README, `scripts/`, `config/`, `k8s/`). Verify
against the live Pod with `env_preflight.py`; the values below are defaults and may be overridden
per user in `k8s/users/<user>/patch.yaml`.

## Platform shape

- Ubuntu 24.04, ROS 2 Jazzy desktop + MoveIt 2 + ros2_control + `rmw_zenoh_cpp` + `rmw_cyclonedds_cpp`,
  Selkies v2.2.1 EGL desktop, rootless Podman, rootless sshd over Ingress WebSocket.
- Air-gapped, single Ingress IP, one RTX PRO 6000 Blackwell `+gfx` MIG slice per user.
  Never target H100/H200/A100/B300 nodes.
- Image: `fritingo/robot-infra:v4` (private registry path `registry.local/robotics/robot-infra:v4`).

## Storage map

| Path | Mode | Purpose |
|---|---|---|
| `/opt/isaac-sim` | read-only PVC | Isaac Sim 6.x install (`isaac-sim.sh`, `python.sh`) |
| `/opt/isaac-sim-assets` | read-only PVC | Offline asset pack (`Isaac/`, `NVIDIA/`) |
| `/home/ubuntu` | RW PVC (100Gi) | Workspaces, `~/.isaac-sim-6.2` portable root and caches |
| `~/.local/share/containers` | RW PVC (80Gi, ext4/xfs) | Podman storage. Never NFS |
| `/dev/shm` | tmpfs 8Gi | Isaac Sim and ROS 2 shared memory; fills silently |
| `/tmp/isaac-sim-ubuntu` | container-local | Kit temp files (kept off PVC) |

Both shared Isaac PVCs exist only when the `shared-isaac-sim` Kustomize component is enabled.

## `launch-isaac-sim`

| Form | Effect |
|---|---|
| `launch-isaac-sim [kit args]` | GUI on the Selkies X11 display |
| `launch-isaac-sim --headless [kit args]` | Adds `--no-window` |
| `launch-isaac-sim --python <script> [args]` | Runs `${ISAAC_SIM_RO_DIR}/python.sh` |

Always injected (GUI/headless): `--portable-root $ISAAC_KIT_PORTABLE_ROOT`,
`--/renderer/multiGpu/enabled=false`, `--/renderer/activeGpu=0`, `--/app/file/ignoreUnsavedOnExit=true`,
`--/exts/omni.kit.telemetry/enabled=false`, and `--/persistent/isaac/asset_root/default` when assets exist.

Environment: `ISAAC_SIM_RO_DIR`, `ISAAC_ASSETS_RO_DIR`, `ISAAC_USER_ROOT` (default
`~/.isaac-sim-6.2`), `ISAAC_TMP_DIR`, `ISAAC_ENABLE_ROS2_BRIDGE=1` (adds `--enable isaacsim.ros2.bridge`),
`ISAAC_SKIP_PREFLIGHT=1`, `ISAAC_DRY_RUN=1` (prints env and command only), `CUDA_CACHE_MAXSIZE`
(4 GiB), EULA variables (`OMNI_KIT_ACCEPT_EULA=YES`). It exports `ISAACSIM_ASSET_ROOT`,
`WARP_CACHE_PATH`, `__GL_SHADER_DISK_CACHE_PATH`, `XDG_*` into `$ISAAC_USER_ROOT`, pins the NVIDIA
Vulkan ICD (`VK_DRIVER_FILES`), and sources `/opt/ros/jazzy/setup.bash` if no ROS env is loaded.

Preflight inside the wrapper requires a Vulkan NVIDIA device. If it exits with
"Vulkan 未偵測到 NVIDIA 硬體渲染裝置", the Pod got a compute-only MIG profile or
`NVIDIA_DRIVER_CAPABILITIES` lacks `graphics`; do not just set `ISAAC_SKIP_PREFLIGHT=1`.

Dry run first: `ISAAC_SKIP_PREFLIGHT=1 ISAAC_DRY_RUN=1 launch-isaac-sim --headless`.

### Standalone script on a read-only PVC

When `${ISAAC_SIM_RO_DIR}/kit/portable.txt` exists the wrapper warns; the script must pass the
portable root itself:

```python
import os
from isaacsim import SimulationApp

extra = ["--/renderer/multiGpu/enabled=false", "--/renderer/activeGpu=0",
         "--/exts/omni.kit.telemetry/enabled=false"]
if os.environ.get("ISAAC_KIT_PORTABLE_ROOT"):
    extra += ["--portable-root", os.environ["ISAAC_KIT_PORTABLE_ROOT"]]
simulation_app = SimulationApp({"headless": True, "width": 1280, "height": 720,
                                "extra_args": extra})
```

## `mig-podman`

Wrapper for rootless Podman inside the Pod. For `run`/`create` it injects: `--security-opt
label=disable`, `--cgroups=disabled`, `--network=host` (the Pod network, not the node), `--ipc=host`,
`/dev/nvidia*`, `/dev/nvidia-caps/*`, `/dev/dri/*`, NVIDIA libs and Vulkan/EGL ICD files read-only,
X11 `DISPLAY`/socket, and ROS env (`ROS_DOMAIN_ID`, `CYCLONEDDS_URI` plus the XML mounted read-only,
`RMW_IMPLEMENTATION`, `ZENOH_*`). User-supplied `--network/--ipc/--cgroups` win. Other subcommands
pass through to `podman`.

| Variable | Effect |
|---|---|
| `MIG_PODMAN_NO_GPU=1` | No GPU devices or driver libs |
| `MIG_PODMAN_NO_X11=1` | No X11 (headless batch) |
| `MIG_PODMAN_ZENOH=auto\|1\|0` | Pass ROS env through / force `rmw_zenoh_cpp` / off |
| `MIG_PODMAN_DRY_RUN=1` | Print the final `podman` command only |

Rootless rules: single UID (empty `/etc/subuid`), `BUILDAH_ISOLATION=chroot`, `pasta` networking,
`keyring=false`. Use `apt-get -o APT::Sandbox::User=root` for temporary installs. Pull from the
internal registry (`registry.local`), not the internet.

## ROS 2 defaults

`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `CYCLONEDDS_URI=file:///etc/ros/cyclonedds.xml`
(interface `lo`, peer `127.0.0.1`, `MaxAutoParticipantIndex=120`), `ROS_DOMAIN_ID` unique per user
(for example 11, 12). This isolates DDS inside the Pod and shares it with inner containers started by
`mig-podman`. Other Pods and robots are reached only through `ros-bridge`.

`rmw_zenoh_cpp` is optional: `supervisorctl start zenohd` (router on `tcp/127.0.0.1:7447`), shared
memory pool 256 MB via `ZENOH_CONFIG_OVERRIDE`.

## `ros-bridge` (zenoh-bridge-ros2dds over Ingress `/zenoh`)

| Command | Effect |
|---|---|
| `ros-bridge serve [--allow RE] [-n NS] [-d ID] [-p 7447]` | Router on `127.0.0.1:7447`; `zenoh-ws` (`:7448`) exposes it at `wss://<user>.selkies.local/zenoh` behind Basic Auth |
| `ros-bridge connect <wss://host/zenoh \| tcp/host:port> [--allow RE] [-n NS] [-u user:pass] [-k]` | Bridge this Pod to a peer or robot |
| `ros-bridge hub [...]` | Join the shared hub using `ROS_BRIDGE_HUB_ENDPOINT` or `ROS_BRIDGE_HUB_WSS_URL` |
| `ros-bridge status \| logs \| stop` | State in `/tmp/ros-bridge-$USER/` (`meta.env`, pidfiles, 10 MB log rotate) |

- Credentials: `-u user:pass` or `ROS_BRIDGE_AUTH`. They are passed to websocat via an environment
  variable so they stay out of `ps`. Never echo them. `-k` (or `ROS_BRIDGE_INSECURE_TLS=1`) accepts
  the internal self-signed wildcard certificate.
- Always restrict with `--allow`, for example `--allow "/chatter|/shared/.*"`. An unrestricted bridge
  forwards every topic, service and action, including images and point clouds.
- Domain note: peers may use different `ROS_DOMAIN_ID`; the bridge handles it. Use `-n` to namespace
  a peer's topics and avoid collisions.
- `ros-bridge connect` to a physical robot makes every allowed command topic live hardware.

## supervisord services

`init-perms` (oneshot), `selkies` (:8080), `sshd` (:2222), `ssh-ws` (:2223), `zenoh-ws` (:7448,
Basic Auth proxy), `zenohd` (stopped by default). Inspect with `supervisorctl status`; logs in
`/tmp/*.log` (10 MB rotation).

## Resource etiquette

Defaults: 4-8 CPU, 16-32 Gi RAM, 8 Gi `/dev/shm`, ephemeral storage 2/12 Gi. `colcon` is capped by
`CMAKE_BUILD_PARALLEL_LEVEL=4` and `MAKEFLAGS=-j4`; keep it. Unbounded builds starve the Selkies
encoder on the same MIG slice and drop desktop frames.

## MIG profiles (RTX PRO 6000, 96 GB)

| Profile | Layout | Use |
|---|---|---|
| `all-1g.24gb.gfx` | 4 x 1g.24gb+gfx | ROS 2, MoveIt 2, light rendering |
| `all-2g.48gb.gfx` | 2 x 2g.48gb+gfx | Isaac Sim, large USD |
| `rtx6000-mixed-1x2g-2x1g-gfx` | 1 x 2g + 2 x 1g | One heavy and two light users |

Resource names: `nvidia.com/mig-1g.24gb.gfx`, `nvidia.com/mig-2g.48gb.gfx`. Only `+gfx` slices
provide Vulkan/RT/NVENC; Isaac Sim rendering needs them. Check `nvidia-smi -L` and `vulkaninfo
--summary`.

## Operations that are not yours

Cluster-level actions (`manage-user.sh apply|hibernate`, GPU Operator MIG changes, Helm upgrades,
seccomp/AppArmor components) belong to the platform operator. Describe the exact command and let the
user run it.
