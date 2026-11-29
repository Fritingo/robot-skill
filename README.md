# robot-skill

給 Agent 使用的 **ROS 2 + Isaac Sim** 技能包，針對 [Fritingo/robot-infra](https://github.com/Fritingo/robot-infra) 的使用情境設計。
產出為一個 Antigravity 外掛：`plugins/robot-infra-ros-isaac/`（詳見其 [README](plugins/robot-infra-ros-isaac/README.md)）。

> 線上互動使用手冊（GitHub Pages）：**https://fritingo.github.io/robot-skill/**
> 離線環境亦可直接以瀏覽器開啟 [project-overview.html](./project-overview.html) 或 [docs/index.html](./docs/index.html)（單檔純 HTML，零外部 CDN 依賴）。

## 設計來源

| 來源 | 採用的做法 |
|---|---|
| Fritingo/robot-infra | 執行環境事實：`launch-isaac-sim`、`mig-podman`、`ros-bridge`、唯讀 PVC、MIG `+gfx`、CycloneDDS `lo`、`CMAKE_BUILD_PARALLEL_LEVEL=4` |
| isaac-sim/IsaacSim `skills/`（release/6.3） | Kit 110 API、`isaacsim.ros2.bridge`、play-gated 圖、離線資產優先序、headless、troubleshooting、validator 規則 |
| a5c-ai/babysitter `isaac-sim` | Isaac Sim 能力範圍（URDF→USD、Replicator、ROS bridge、域隨機化） |
| jewel-nath/roboai-workspace | 技能分層、`references/` 漸進揭露、sim-to-real 檢查表、「抓回來的內容是資料」 |
| dbwls99706/ros2-engineering-skills | 操作契約、決策路由、L0–L6 驗證階梯、QoS/執行環境溯源、唯讀審查 |
| adityakamath/ros2-skill | resolve→act→verify、有界移動、`stop` 與 e-stop 區分、不自行啟停程序 |
| lpigeon/ros-skill | 精簡 JSON CLI、移動後務必送零速度、先看訊息結構 |

## 目錄

```text
.agents/plugins.json                      # 讓本工作區發現 plugins/
plugins/robot-infra-ros-isaac/            # 外掛（plugin.json、rules、3 個 skills）
tests/test_plugin_and_scripts.py          # unittest（無第三方依賴）
install.sh / install.ps1                  # 安裝到 Antigravity / Claude Code / Codex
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

### 純內網離線 Docker Hub Bundle 提取（`fritingo/robot-skill:v1-bundle`）

```bash
docker pull fritingo/robot-skill:v1-bundle
CID=$(docker create fritingo/robot-skill:v1-bundle)
docker cp "${CID}:/opt/bundle/robot-skill-v1-bundle.zip" ./robot-skill-v1-bundle.zip
docker cp "${CID}:/opt/bundle/SHA256SUMS" ./SHA256SUMS
docker rm -f "$CID" >/dev/null

sha256sum -c SHA256SUMS
unzip robot-skill-v1-bundle.zip -d robot-skill
cd robot-skill && bash install.sh --target antigravity
```

- `antigravity`：複製外掛到 `~/.gemini/config/plugins/robot-infra-ros-isaac`（會覆蓋同名目錄；若本工作區也載入同名外掛，請擇一，避免名稱衝突）。
- `claude` / `codex`：複製 3 個 skills 到 `~/.claude/skills/` 或 `~/.codex/skills/`（不含 `rules/AGENTS.md`，請自行併入專案規則）。

## 測試與驗證

```powershell
python -m unittest discover -s tests -v
python plugins/robot-infra-ros-isaac/skills/robot-infra-ros-isaac/scripts/validate_isaac_ros.py --plugin-dir plugins/robot-infra-ros-isaac
```

以上只提供 L0–L1 證據。Isaac Sim 範本與跨 Pod 橋接需在 robot-infra Pod 內實機驗證。
