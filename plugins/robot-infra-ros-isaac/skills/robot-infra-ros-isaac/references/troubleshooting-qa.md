# Troubleshooting and pre-delivery QA

Diagnose with read-only checks first (`env_preflight.py`). Change one variable at a time.

```text
Symptom?
  no GPU / Vulkan error -> A      read-only FS / portable.txt -> B     asset or Nucleus stall -> C
  no topics / frozen clock -> D   data silently missing -> E           ros-bridge problem -> F
  podman problem -> G             hang (start/load/shutdown) -> H      black / dark frame -> I
  OOM / shm full -> J             desktop stutters during build -> K
```

| # | Symptom | Likely cause | Check and fix |
|---|---|---|---|
| A | `Vulkan 未偵測到 NVIDIA 硬體渲染裝置`, no RTX renderer | Compute-only MIG, `NVIDIA_DRIVER_CAPABILITIES` lacks graphics, wrong ICD | `nvidia-smi -L`, `vulkaninfo --summary`; need a `+gfx` slice and `capabilities=all`. Operator fixes the Pod spec. Do not hide it with `ISAAC_SKIP_PREFLIGHT=1` |
| B | `Read-only file system`, crash writing Kit data, `portable.txt` warning | Writing into `/opt/isaac-sim` | Use `launch-isaac-sim`; in scripts pass `--portable-root $ISAAC_KIT_PORTABLE_ROOT`; outputs to `$HOME` |
| C | Startup or stage load stalls, S3/Nucleus timeouts | No external network, asset root not set | Confirm `ISAACSIM_ASSET_ROOT=/opt/isaac-sim-assets` (has `Isaac`, `NVIDIA`); `--/omni/client/enabled=false`; client timeout 10 s; check missing references with `layer.GetExternalReferences()` |
| D | `ros2 topic list` lacks sim topics, `/clock` static | Timeline paused, bridge not enabled, `ROS_DOMAIN_ID`/RMW mismatch, wrong shell env | Press play; `ISAAC_ENABLE_ROS2_BRIDGE=1`; compare `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI` between shells; relaunch from a correctly sourced shell. Never patch `LD_LIBRARY_PATH` live. Missing custom message types: source system Jazzy + overlay before launch |
| E | Subscriber receives nothing though topic exists | QoS incompatibility (BEST_EFFORT pub vs RELIABLE sub, TRANSIENT_LOCAL late joiner), different frame or namespace, wrong time source | `ros2_live_probe.py qos-check --topic T`; `ros2 topic info -v`; check `use_sim_time` |
| F | `ros-bridge` 401 / refuses / floods | Missing credentials, TLS self-signed, no `--allow` | `-u user:pass` or `ROS_BRIDGE_AUTH`; `-k`; add `--allow`; `ros-bridge status`, `ros-bridge logs`; check ports 7447/7448/7449 |
| G | `cannot clone: Operation not permitted`, `create keyring`, `fuse: device not found`, apt sandbox error | Seccomp/AppArmor component missing, Podman storage not on its own PVC, rootless apt | Operator enables `seccomp-podman-localhost` / `apparmor-unconfined`; check `containers.conf` (`keyring=false`); use `apt-get -o APT::Sandbox::User=root` |
| H1 | Startup hang | Extension conflict, renderer init, thread oversubscription, Nucleus login popup | `--/app/extensions/exclude='["ext"]'`, `--vulkan`, `--reset-user`, thread count flags, `limit_cpu_threads`; kill and restart on login popup |
| H2 | Stage load hang | >1,000 USD layers, broken references | Count `stage.GetUsedLayers()`; package into library layers; audit external references |
| H3 | First launch very slow | MDL shader compile (5-15 min), cache in new portable root | Normal once; keep `~/.isaac-sim-6.2/cache`; do not wipe |
| H4 | `SimulationApp.close()` never returns | `carb.tasking` deadlock holding the GIL | `SIGALRM` watchdog around close (see `isaac-sim-kit110.md`); Python timers will not fire |
| H5 | Hang at first play / physics | No `PhysicsScene`, contact storm, huge GPU rigid-body count | Define scene first, enable stabilization, reduce colliders |
| H6 | Replicator or capture hangs | Timeline not playing, no app update before capture | Play first; one update before `step_async`; attach annotators before run |
| I | Black or dark frame | No lights, wrong render mode, no warm-up, flat exposure | Add `DomeLight` + `DistantLight`; `RayTracedLighting`; ACES `op=4`; wait ~120 updates; set `DISPLAY`; `validate_isaac_ros.py --image` (>= 150 KB, mean RGB > 30) |
| J1 | CUDA/VRAM OOM | Too many prims or envs for slice | `nvidia-smi`; cap below 90 %; instanceable assets; lower resolution or `num_envs`; compare to the MIG table |
| J2 | `/dev/shm` full, strange ROS or Kit failures | Stale `carb-*` segments, large shared memory use | `df -h /dev/shm`; list `/dev/shm/carb-*` and remove only your own stale files after confirming no Isaac process (`pgrep -af kit/kit`) |
| K | Desktop frame drops during `colcon build` | Parallel build starves the Selkies encoder | Keep `CMAKE_BUILD_PARALLEL_LEVEL=4`, `MAKEFLAGS=-j4`; build in a lower priority (`nice`) |

Kill and relaunch: ensure zero Kit processes first (`pgrep -af "kit/kit"`) and never kill another
user's process. Every long process you start must be stoppable by PID file or `pkill` of your own PID.

## Pre-delivery QA checklist

Run `validate_isaac_ros.py` and confirm:

| Check | Tool |
|---|---|
| No deprecated `omni.isaac.*`, `omni.isaac.lab` | `--script` (error) |
| `SimulationApp` first, with `width`/`height` | `--script` (error) |
| No hardcoded home paths, `s3://`, `omniverse://`, private IPs | `--script` (error) |
| No blocking spin inside callbacks | `--script` (error) |
| Portable root handled, lights present, RT2 not PathTracing, close guard, play-gated bridge | `--script` (warning) |
| `setup.py` installs launch/config, `use_sim_time` forwarded, QoS pairs compatible | `--ros-ws` |
| Frame not black, size and brightness plausible | `--image` |
| Simulation ran at least 3 s, velocities finite, `/clock` advanced | manual / `ros2_live_probe.py` |
| Output dir configurable (env var or argument) | manual |
| Report states the verification level and what was not run | manual |

A clean static run is L0-L1 evidence only. Say so.
