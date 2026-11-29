# robot-infra-ros-isaac（Antigravity 外掛）

讓 Agent 在 [Fritingo/robot-infra](https://github.com/Fritingo/robot-infra) v4 Pod 內正確使用 **ROS 2 Jazzy** 與 **NVIDIA Isaac Sim 6.x（Kit 110）**：
純內網（air-gapped）、RTX PRO 6000 `+gfx` MIG、唯讀 Isaac PVC、CycloneDDS 鎖定 `lo`、`ros-bridge` 跨 Pod 橋接。

## 內容

| 類型 | 名稱 | 用途 |
|---|---|---|
| 規則（常駐） | `rules/AGENTS.md` | 必守不變條件：`launch-isaac-sim`、唯讀 PVC、`isaacsim.*`、離線資產、`/clock`、安全 |
| Skill | `robot-infra-ros-isaac` | 主流程、決策路由、L0–L6 驗證階梯；含 5 份參考文件與 4 支腳本 |
| Skill | `isaac-sim-workflow-qa` | 建場景、URDF→USD、感測器、SDG、live 迭代、截圖與交付 QA；含兩個範本 |
| Skill | `ros2-bridge-ops` | 即時 ROS 2 診斷、`ros-bridge`、QoS/TF/`/clock`、受限速度的安全移動 |

## 腳本（皆僅用 Python 3.10+ 標準庫）

位於 `skills/robot-infra-ros-isaac/scripts/`：

- `env_preflight.py`：唯讀環境檢查（工具、GPU/MIG、Vulkan、PVC、`/dev/shm`、ROS 環境、bridge 狀態）。
- `validate_isaac_ros.py`：靜態品質閘門（`--script`、`--ros-ws`、`--image`、`--plugin-dir`）。
- `isaac_remote_client.py`：只允許 loopback 的 Isaac `python_server` 客戶端。
- `ros2_live_probe.py`：有逾時上限的 ROS 2 探測與 `safe-move`（最後一定送零速度；外部 bridge 啟用時拒絕）。

## 使用

外掛在本工作區自動載入（`.agents/plugins.json`），Skill 於下一回合生效。範例提問：

- 「檢查目前 Pod 的 MIG +gfx、Vulkan、Isaac PVC 與 ROS 2 環境」
- 「寫一個相容唯讀 PVC 與離線資產的 Isaac Sim ROS 2 模擬腳本並驗證」
- 「診斷 /clock 不動與 QoS，並用安全限速驗證移動」

## 限制（請務必閱讀）

- 作者環境沒有 GPU 也沒有 Isaac Sim，範本與 OmniGraph 屬性名稱**未實機執行**，屬 L0–L1 證據；請在 Pod 內先跑一次並以 `clock-check` 確認。
- `isaac_remote_client.py` 的連線協定依 NVIDIA 上游 `isaacsim_send.py`（送出原始碼、半關閉、讀 JSON），未對真實伺服器測試。
- 叢集層操作（`manage-user.sh`、MIG、Helm、seccomp）屬維運，Skill 只會提供指令，不會代為執行。
