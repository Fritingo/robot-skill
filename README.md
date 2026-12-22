# robot-skill (v3.7.0)

給 Agent 使用的 **Blender 4.5 + Isaac Sim 6.2 + ROS 2 Jazzy + MoveIt 2** 技能包，針對 [Fritingo/robot-infra](https://github.com/Fritingo/robot-infra) **v3.0.0**（100 租戶 / 4 台專用 GPU 節點 / 5 個團隊 Namespace / 純內網 Air-Gap 無 HTTPS / 固定 `dev` UID 1000 / B3 + NAS 7 重掛載〔Podman 雙模式：預設 `robot-local-path` 本機 NVMe PVC 或選配傳統 `emptyDir`〕 / XFCE4 X11 + WebRTC `status.hostIP` / 雙零迴圈 Helm Charts `robot-platform` + `robot-workspace` / 唯讀 Prometheus+Grafana DCGM 監控）設計。
產出為一個 Antigravity 外掛：`plugins/robot-infra/`（詳見其 [README](plugins/robot-infra/README.md)）。

> 線上互動使用手冊（GitHub Pages）：**https://fritingo.github.io/robot-skill/**
> 離線環境亦可直接以瀏覽器開啟 [project-overview.html](./project-overview.html) 或 [docs/index.html](./docs/index.html)（單檔純 HTML，零外部 CDN 依賴）。

## 3-Repo 生態系版本相容矩陣（v3.0）

| Repository | 版本 | Docker Hub / Registry Tags | 職責 |
| :--- | :---: | :--- | :--- |
| `Fritingo/robot-infra` | **v3.0.0** | `registry.internal:5000/robot-infra/workspace:3.0.0`（Docker Hub: `fritingo/robot-infra:v3.0.0`, `:minimal`, `:latest`） | 100 租戶 Air-Gap HTTP-Only K8s GPU 桌面平台、雙模式 Podman 儲存（預設 `robot-local-path` NVMe PVC / 選配 `emptyDir`）、雙 Helm Charts (`robot-platform` + `robot-workspace`) |
| `Fritingo/robot-skill` | **v3.7.0** | `fritingo/robot-skill:v3`, `:v3.7.0`, `:latest`（離線 Skill Bundle，基底 `busybox:1.38-musl`） | 7 核心技能（含 `bob-cad-physics`）與 10 支 CLI 靜態/實機預檢工具 (`plugins/robot-infra/`, `version: 3.7.0`) |
| `Fritingo/robot-curobo` | **v1.2.0** | Skill Bundle: `fritingo/robot-curobo:v1`, `:v1.2.0`, `:latest`；內層執行映像: `localhost/robot-curobo:v2-jazzy`（`registry.internal:5000/robot-curobo:v2-jazzy`） | 可組合 GPU 運動規劃 (`curobo-podman-motion`)，支援 NAS 持久化 JIT 快取 `/home/dev/.local/curobo_cache/{warp,curobo}` |

### 離線 Air-Gap Docker Images 總覽（詳見 `robot-infra/doc/01-production-deploy.md`）
- **A1. 核心工作區（必備）**：`registry.internal:5000/robot-infra/workspace:3.0.0`。
- **A2. `robot-local-path` 本機 NVMe PVC 模式專用（選配 `emptyDir` 模式免用）**：`registry.internal:5000/rancher/local-path-provisioner:v0.0.39`（單倉鏡像：`fritingo/robot-infra:local-path-provisioner-v0.0.39`，GPU 節點隔離控制器，`PROVISIONER_NAME: robot-infra.io/local-path`）與 `registry.internal:5000/library/busybox:1.38-musl`（單倉鏡像：`fritingo/robot-infra:busybox-1.38-musl`，`/var/lib/robot-local-path` 目錄初始化與 `chown 1000:1000` Helper Pod）。
- **A3. 選配租戶 / 煙霧測試子容器映像**：`registry.internal:5000/robot-infra/rdp-router:3.0.0`（單一入口多租戶 RDP X.224 路由，`fritingo/robot-infra:rdp-router-3.0.0`，`0/0` CVE）、`registry.internal:5000/robot-curobo:v2-jazzy`、`registry.internal:5000/library/ubuntu:24.04`（`SMOKE_GPU_IMAGE`）、`registry.internal:5000/library/busybox:1.38-musl`（`SMOKE_COMPOSE_IMAGE`，與 A2 共用取代 `alpine:3.20`）、`registry.internal:5000/library/ros:jazzy-ros-base`（`SMOKE_ROS_IMAGE` / `Dockerfile.curobo` 基底）。
- **B. 離線技能套件包（一次性解壓至 `/opt/robot-skills` ROX PVC，非 K8s 執行 Pod）**：`fritingo/robot-skill:v3.3.0`、`fritingo/robot-curobo:v1.2.0`。
- **C. 建置機基底映像（僅外網/CI `FROM`）**：`node:22-slim`、`golang:1.26.12-bookworm`、`ubuntu:24.04`、`ros:jazzy-ros-base`、`busybox:1.38-musl`。

## 7 個核心技能（Skills）

| Skill | 職責範圍 |
|---|---|
| `robot-infra-orchestrator` | 總控路由、v3.0 環境預檢（固定 `dev` UID 1000、B3 + NAS 7 重掛載、動態 XRDP TLS `/run/user/1000/xrdp/key.pem`、FastDDS `127.0.0.1` UDPv4-only / `shm`、Rootless Podman `--network=host`、零干擾 `NetworkPolicy` + `ROS_DOMAIN_ID`）、L0–L6 驗證階梯 |
| `blender-mcp-usd` | Blender 4.5 + MCP（`9876`）建模、材質貼圖、場景組裝與 USD 匯出前檢查（座標軸、尺度、`COL_Collision` 碰撞/幾何清理） |
| `bob-cad-physics` | Bob v1.0.3 水密 CAD/物理驗證、FDM 可列印性/懸垂/空腔探針/`ManipulationAssetBundle` 閘門、Hardware-Last 軟硬協同設計（`parts_manifest.json`、4-bucket autopsy、配對 CRN McNemar 顯著性）與 CAE `STRICT_REAL_SOLVE` 路由 |
| `isaac-sim-scene-sim` | Isaac Sim 6.2（Kit 110）場景建置、URDF/MJCF/USD 匯入、物理模擬（PhysX）、感測器設定與離線資產（`/opt/isaac-assets`）優先序 |
| `isaac-sim-autonomy-sdg` | Replicator 合成資料生成（SDG）、域隨機化（Domain Randomization）、單張 ChArUco 工作站校正安全閘門、自動標註與自主導航/控制整合 |
| `ros2-isaac-bridge-ops` | `isaacsim.ros2.bridge`、FastDDS（`rmw_fastrtps_cpp`）、MoveIt 2（`MoveItPy`、`moveit_servo`）、Nav2、有界控制、`param-provenance` 與 `stop`/e-stop |
| `robot-infra-troubleshooting` | Pod/GPU/MIG `+gfx`、B3 + NAS 掛載與快取、Rootless Podman (`mig-podman`)、FastDDS、XFCE4 X11 / 動態 XRDP TLS / SSH、USD/資產路徑、Bridge QoS 與 headless 故障排除 |

## 10 個 CLI 工具

| CLI 工具 | 路徑 | 用途 |
|---|---|---|
| `env_preflight.py` | `plugins/robot-infra/skills/robot-infra-orchestrator/scripts/env_preflight.py` | v3.0 Pod 環境預檢（固定 `dev`、B3 + NAS、動態 XRDP TLS、FastDDS、Rootless Podman 與連接埠） |
| `validate_isaac_ros.py` | `plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py` | 外掛、腳本、Blender USD、ROS 2 工作區、PNG 與報告之 L0–L1 靜態驗證 |
| `blender_mcp_client.py` | `plugins/robot-infra/skills/blender-mcp-usd/scripts/blender_mcp_client.py` | Blender MCP（`127.0.0.1:9876`）連線、場景稽核（`scene-audit`）與 headless 執行 |
| `bob_physics_gate.py` | `plugins/robot-infra/skills/bob-cad-physics/scripts/bob_physics_gate.py` | Bob `.pipe` 水密/genus/質量與 FK 運動學軌跡閘門 |
| `run_one_shot_pipeline.py` | `plugins/robot-infra/skills/bob-cad-physics/scripts/run_one_shot_pipeline.py` | 一鍵 CAD → 運動學 → Isaac/ROS 2 驗證管線 |
| `printable_cad_gate.py` | `plugins/robot-infra/skills/bob-cad-physics/scripts/printable_cad_gate.py` | Binary/ASCII STL 水密、FDM 可列印性、底面附著、懸垂、空腔探針與 `ManipulationAssetBundle` 閘門 |
| `codesign_eval_gate.py` | `plugins/robot-infra/skills/bob-cad-physics/scripts/codesign_eval_gate.py` | `parts_manifest.json` 供電/BOM 契約、4-bucket autopsy 與配對 CRN McNemar 顯著性比較閘門 |
| `workcell_calibration_gate.py` | `plugins/robot-infra/skills/isaac-sim-autonomy-sdg/scripts/workcell_calibration_gate.py` | 單張 ChArUco `.robot_calibration.json` 驗證、白話報表與 sweep 安全閘門 |
| `isaac_remote_client.py` | `plugins/robot-infra/skills/isaac-sim-scene-sim/scripts/isaac_remote_client.py` | Isaac Sim `python_server`（`127.0.0.1:8226`）遠端 stage/prim/timeline/截圖控制 |
| `ros2_live_probe.py` | `plugins/robot-infra/skills/ros2-isaac-bridge-ops/scripts/ros2_live_probe.py` | ROS 2 圖譜、`/clock`、QoS、TF、`param-provenance` 與有界運動探測 |

## 設計來源與對齊

| 來源 | 採用的做法 |
|---|---|
| `Fritingo/robot-infra`（**v3.0.0**） | 100 租戶 / 4 GPU 節點 / 5 團隊 Namespace、純 Air-Gap 無 HTTPS（WebRTC `SELKIES_WEBRTC_PUBLIC_IP` 自動帶入 `status.hostIP`）、固定 `dev`（UID 1000）、B3 + NAS 7 重掛載（`/home/dev` 40Gi、`/opt/isaac-assets` & `/opt/robot-skills` ROX、`containers` 60Gi **預設 `robot-local-path` 本機 NVMe PVC / 選配 `emptyDir`**、`.cache` 10Gi `emptyDir`）、雙零迴圈 Helm Charts（`charts/robot-platform` + `charts/robot-workspace`）、`doc/01-production-deploy.md`、`fleet/{teams.yaml,tenants.csv}` + `scripts/{render-fleet.sh,verify-deploy.sh,init-gpu-node.sh,smoke-test-tenant.sh}`、FastDDS `fastdds-localhost.xml` / `fastdds-shm.xml`、唯讀 Prometheus+Grafana DCGM 監控（`DCGM_FI_DEV_GPU_UTIL`/`DCGM_FI_DEV_FB_USED`/`DCGM_FI_DEV_FB_FREE`） |
| `isaac-sim/IsaacSim`（`release/6.2/skills`） | Isaac Sim 官方技能領域：Kit 110 API、`isaacsim.ros2.bridge`、play-gated 圖、USD/URDF/PhysX/Replicator/SDG、離線資產優先序、headless |
| `dbwls99706/ros2-engineering-skills`（v1.11.0） | 7 條款操作契約、Gate Provenance、Runtime Provenance、`rclpy.Future.result()` 回呼規範、L0–L6 驗證階梯、唯讀審查 |
| `adityakamath/ros2-skill` & `lpigeon/ros-skill` | resolve → act → verify、有界移動、`stop` 與 e-stop 區分、移動後務必送零速度、精簡 JSON CLI |
| `robotics-overview` / `charuco-calibration` / `cad-simulation` / `printable-cad-to-mujoco` / `hardware-skill-codesign` | v3.7.0 對齊：Smallest-Set 路由矩陣、單張 ChArUco 校正與安全 sweep 閘門、FDM/空腔/`ManipulationAssetBundle` 契約、Hardware-Last 軟硬協同設計（4-bucket autopsy、CRN McNemar）與 CAE `STRICT_REAL_SOLVE` 路由 |

## 目錄結構

```text
.agents/plugins.json                      # 讓本工作區發現 plugins/
plugins/robot-infra/                      # v3.4.0 外掛（plugin.json、rules、7 個 skills，含 bob-cad-physics）
tests/test_plugin_and_scripts.py          # unittest（無第三方依賴）
install.sh / install.ps1                  # 安裝到 Antigravity / Claude Code / Codex
Dockerfile.bundle                         # 離線 Docker Bundle（fritingo/robot-skill:v3.3.0）
project-overview.html / docs/index.html   # 單檔純 HTML 互動使用手冊（兩者 byte-for-byte 相同）
```

## 安裝

本工作區：開啟即自動載入。其他位置：

```powershell
# Windows
powershell -ExecutionPolicy Bypass -File install.ps1 -Target antigravity -DryRun   # 先預覽
powershell -ExecutionPolicy Bypass -File install.ps1 -Target antigravity
```

```bash
# robot-infra Pod 或 Linux（Target: antigravity | claude | codex | all）
bash install.sh --target antigravity --dry-run
bash install.sh --target antigravity
```

### 純內網離線 Docker Bundle 提取（`fritingo/robot-skill:v3.3.0` / `:v3` / `:latest`）

```bash
docker pull fritingo/robot-skill:v3.3.0
CID=$(docker create fritingo/robot-skill:v3.3.0)
docker cp "${CID}:/opt/bundle/robot-skill-v3-bundle.zip" ./robot-skill-v3-bundle.zip
docker cp "${CID}:/opt/bundle/SHA256SUMS" ./SHA256SUMS
docker rm -f "$CID" >/dev/null

sha256sum -c SHA256SUMS
unzip robot-skill-v3-bundle.zip -d robot-skill
cd robot-skill && bash install.sh --target antigravity
```

- `antigravity`：複製外掛到 `~/.gemini/config/plugins/robot-infra`。
- `claude` / `codex`：複製 6 個 skills 到 `~/.claude/skills/` 或 `~/.codex/skills/`（不含 `rules/AGENTS.md`，請自行併入專案規則）。

## 測試與驗證（L0–L1）

```bash
python3 -m unittest discover -s tests -v
python3 plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py --plugin-dir plugins/robot-infra --strict
```

以上只提供 L0–L1 證據。Isaac Sim 範本、Blender 4.5 MCP 與 MoveIt 2 / Rootless Podman 橋接需在 `robot-infra` v3.0 Pod 內實機驗證。
