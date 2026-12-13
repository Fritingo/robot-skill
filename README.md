# robot-skill (v3.0.0)

給 Agent 使用的 **Blender 4.5 + Isaac Sim + ROS 2 Jazzy + MoveIt 2** 技能包，針對 [Fritingo/robot-infra](https://github.com/Fritingo/robot-infra)（`minimal` 多租戶氣隙架構）設計。
產出為一個 Antigravity 外掛：`plugins/robot-infra/`（詳見其 [README](plugins/robot-infra/README.md)）。

> 線上互動使用手冊（GitHub Pages）：**https://fritingo.github.io/robot-skill/**
> 離線環境亦可直接以瀏覽器開啟 [project-overview.html](./project-overview.html) 或 [docs/index.html](./docs/index.html)（單檔純 HTML，零外部 CDN 依賴）。

## 6 個核心技能（Skills）

| Skill | 職責範圍 |
|---|---|
| `robot-infra-orchestrator` | 總控路由、多租戶氣隙環境事實（FastDDS `127.0.0.1` UDPv4-only、`SUBNET`、Rootless Docker `--network=host`、K8s `NetworkPolicy` + `ROS_DOMAIN_ID`）、L0–L6 驗證階梯 |
| `blender-mcp-usd` | Blender 4.5 + MCP（`9876`）建模、材質貼圖、場景組裝與 USD 匯出前檢查（座標軸、尺度、碰撞/幾何清理） |
| `isaac-sim-scene-sim` | Isaac Sim 場景建置、URDF/MJCF/USD 匯入、物理模擬（PhysX）、感測器設定與離線資產優先序 |
| `isaac-sim-autonomy-sdg` | Replicator 合成資料生成（SDG）、域隨機化（Domain Randomization）、自動標註與自主導航/控制整合 |
| `ros2-isaac-bridge-ops` | `isaacsim.ros2.bridge`、FastDDS（`rmw_fastrtps_cpp`）、MoveIt 2（`MoveItPy`、`moveit_servo`）、Nav2、有界控制、`param-provenance` 與 `stop`/e-stop |
| `robot-infra-troubleshooting` | Pod/GPU/MIG `+gfx`、Rootless Docker、FastDDS 探索、USD/資產路徑、Bridge QoS 與 headless 故障排除 |

## 5 個 CLI 工具

| CLI 工具 | 路徑 | 用途 |
|---|---|---|
| `env_preflight.py` | `plugins/robot-infra/skills/robot-infra-orchestrator/scripts/env_preflight.py` | Pod 環境與 FastDDS / Rootless Docker 預檢 |
| `validate_isaac_ros.py` | `plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py` | 外掛與技能結構 L0–L1 靜態驗證 |
| `blender_mcp_probe.py` | `plugins/robot-infra/skills/blender-mcp-usd/scripts/blender_mcp_probe.py` | Blender MCP（`9876`）連線與場景探測 |
| `isaac_usd_audit.py` | `plugins/robot-infra/skills/isaac-sim-scene-sim/scripts/isaac_usd_audit.py` | USD/URDF 靜態稽核 |
| `ros2_live_probe.py` | `plugins/robot-infra/skills/ros2-isaac-bridge-ops/scripts/ros2_live_probe.py` | ROS 2 圖譜、`/clock`、QoS、TF、`param-provenance` 與有界運動探測 |

## 設計來源與對齊

| 來源 | 採用的做法 |
|---|---|
| `Fritingo/robot-infra`（`main` / `minimal`） | 多租戶氣隙架構、FastDDS（`rmw_fastrtps_cpp`、`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`、`/etc/ros/fastdds-localhost.xml` `127.0.0.1` UDPv4-only 無 SHM）、Outer↔Inner Rootless Docker（`--network=host`）、每租戶 `ROS_DOMAIN_ID` + K8s `NetworkPolicy`、MoveIt 2 預裝 |
| `isaac-sim/IsaacSim`（`release/6.2/skills`） | Isaac Sim 官方技能領域：Kit API、`isaacsim.ros2.bridge`、play-gated 圖、USD/URDF/PhysX/Replicator/SDG、離線資產優先序、headless |
| `dbwls99706/ros2-engineering-skills`（v1.11.0） | 7 條款操作契約、Gate Provenance、Runtime Provenance、`rclpy.Future.result()` 回呼規範、L0–L6 驗證階梯、唯讀審查 |
| `adityakamath/ros2-skill` & `lpigeon/ros-skill` | resolve → act → verify、有界移動、`stop` 與 e-stop 區分、移動後務必送零速度、精簡 JSON CLI |

## 目錄結構

```text
.agents/plugins.json                      # 讓本工作區發現 plugins/
plugins/robot-infra/                      # v3 外掛（plugin.json、rules、6 個 skills）
tests/test_plugin_and_scripts.py          # unittest（無第三方依賴）
install.sh / install.ps1                  # 安裝到 Antigravity / Claude Code / Codex
Dockerfile.bundle                         # 離線 Docker Bundle（robot-skill-v3-bundle.zip）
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

### 純內網離線 Docker Hub Bundle 提取（`fritingo/robot-skill:v3-bundle`）

```bash
docker pull fritingo/robot-skill:v3-bundle
CID=$(docker create fritingo/robot-skill:v3-bundle)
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
python3 plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py --plugin-dir plugins/robot-infra
```

以上只提供 L0–L1 證據。Isaac Sim 範本、Blender 4.5 MCP 與 MoveIt 2 / Rootless Docker 橋接需在 `robot-infra` Pod 內實機驗證。
