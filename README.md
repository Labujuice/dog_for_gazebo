# 🐕 Go2 Quadruped Control in Gazebo Harmonic

本 repo 有**兩隻狗**，依環境選一隻啟動：

| | A. quad-sdk 原版 Go2 | B. Standalone Go2 |
|---|---|---|
| 模型 | Unitree Go2（quad-sdk submodule 內） | 自建 SDF，簡化幾何，套用 Go2 真實扭矩/速度限位（細節見 docs/STANDALONE.md） |
| 控制器 | CMU quad-sdk NMPC + WBC（ROS 2 Jazzy，見 docs/QUAD_SDK_AUDIT.md） | trot/walk 步態 + IK + IMU 姿態回饋（純 gz transport） |
| 需求 | Docker / ROS 2 Jazzy + Gazebo Harmonic，submodule init | gz-sim 8.x + Python（`gz.transport13`，例如 `go2-quadruped-control:latest` 容器；本機 Garden 7.9.0 不適用） |
| 控制 Topics | ROS 2：`/{robot_ns}/cmd_vel`、`/cmd_vel`（relay）、`/{robot_ns}/control/mode`（另有 `/go2/*` FSM/姿態/遙測） | gz transport：`/model/go2/*`（`cmd_vel`、`posture`、`jump`、`gait`、`imu`） |
| 啟動 | `./run.sh`（見下方快速開始） | `./run_standalone.sh` |
| 驗證 | PS4 手把 + FSM 行為測試 | `./run_standalone.sh --headless-test` |
| 已驗證行為 | `go2-quadruped-control:latest` headless（`8fd7e25`、`d12834d`）：`robot_1` 站立/全向移動/旋轉/停止/坐下、`ESTOP` 急停與 `[0,1]` 恢復、`L1` 放開煞停、鍵盤（含方向鍵不誤觸 `ESTOP`）與模擬 PS4 `/joy`、`go2_teleop.launch.py`、`dog2` 自訂 `init_pose` 皆通過；`test_go2_behaviors.py` 冷啟動 **7/7 通過**（`68.165s`；`TEST 2`/`TEST 5` 未注入墜落/衝量）。**不支援**：`/go2/posture_cmd`（`L2/R2`/`r`/`f` 高度、`D-pad` roll/pitch、`Triangle`/`j` 跳躍，0 `quad-sdk` subscriber）、翻覆自救；`/{ns}/imu` 約 `~2 Hz`（`2.07 Hz`）；實體 PS4/GUI 未測（見 docs/QUAD_SDK_AUDIT.md） | `gz-sim 8.15.0` headless（`8fa756d`）`RESULT UPRIGHT`：yaw 符號修正為 CCW（`+0.89 rad/s`）、正值 `posture` 夾限 `[0.09, 0.39]`；前進/後退/側移/旋轉/蹲/趴/站/跳/蹲姿跳躍(`apex=0.540`, `end_z=0.217`)/watchdog(`drift=0.000`)/`gait` `0->1->0` 即時切換（`walk` 平地漂移較大）皆直立通過。限制：單次 `gz topic -p` 延遲 `~0.93s` 且約 20–30% 掉包（建議常駐 `gz.transport13`）、低 RTF 下跳躍易翻覆（wall time）、樓梯 `RESULT FELL`（見 docs/STANDALONE.md） |

Standalone 版細節見 [docs/STANDALONE.md](docs/STANDALONE.md)；步行渲染圖 `docs/images/` 尚未上傳。
兩隻狗的控制／感測 topic 零衝突（A 用 ROS 2 `/{robot_ns}/*`、`/cmd_vel` relay 等，B 用 gz `/model/go2/*`），**但並存有兩個已知限制**：(1) 兩版皆在 `GZ_SIM_RESOURCE_PATH` 定義 `model://go2`（A 在前會使 `standalone_world.sdf` 找不到 `go2.sdf` 而崩潰，B 在前則 `quad-sdk` 缺 `dae/` mesh）；(2) 兩版皆發布 gz `/clock`，若同時啟動兩個 `gz sim` server 需分開 `GZ_PARTITION`（見 docs/INTEGRATION.md）。

---

基於 CMU **quad-sdk** 開源框架，在 **Gazebo Harmonic (gz-sim 8.x)** 中使用 **PS4 手把**（DualShock 4）即時操控 **Unitree Go2** 四足機器狗的 **ROS 2 Jazzy** 生產級控制專案。

---

## 🌟 核心特點

1. **傳統動力學與現代控制工程**：採用 NMPC + WBC + QP + 阻抗控制，不依賴強化學習黑盒子。
2. **完全掌握關節級控制**：不依賴原廠封閉 API，直接掌握 12 軸力矩與關節命令。
3. **過阻尼接觸力學調優**：徹底解決 Gazebo ODE 預設彈力球彈跳與滾動失穩問題（`kp=250k`, `kd=2500`, `restitution=0`，方形腳掌接觸面）。
4. **完整 PS4 手把與 FSM 狀態機**：支援站立、平衡行走、坐下、急停與 `ESTOP` 恢復（`SAFETY -> SIT -> READY`）。註：跳躍與軀幹姿態微調僅發布 `/go2/posture_cmd`，尚未接線至 `quad-sdk`；翻覆後無法自救。
5. **獨立模組化設計**：可透過 ROS 2 標準介面（`/cmd_vel`, `/odom`, `/imu`, `/joint_states`）無縫整合至任何大型城市模擬專案。

---

## 🎮 PS4 DualShock 4 按鍵映射表

| 按鍵 / 搖桿 | 對應動作 | 說明 |
|------------|---------|------|
| **左搖桿 (Left Stick)** | `vx`, `vy` | 前後推：前進 / 後退；左右推：左平移 / 右平移 |
| **右搖桿 (Right Stick)** | `wz` | 左右推：原地左轉 / 右轉 |
| **L1 鍵** | 使能移動 (Deadman Switch) | 必須按住 L1 才能發布移動速度指令 |
| **R1 鍵** | Turbo 模式 | 按住 R1 時移動與旋轉速度倍率提升 1.5 倍 |
| **X 鍵** (Button 0) | `STAND_UP` | 從趴地狀態平滑站立 |
| **○ 鍵** (Button 1) | `BALANCE` | 原地平衡站立，清除運動速度 |
| **△ 鍵** (Button 2) | `JUMP` | 僅更新 FSM / `/go2/posture_cmd`（`quad-sdk` 未訂閱，A 版無動作） |
| **□ 鍵** (Button 3) | `SIT_DOWN` | 從站立姿態平滑折疊坐下趴地 |
| **OPTIONS 鍵** (Button 9) | `ESTOP` | 緊急停止，切換安全阻尼狀態並煞停（按 `X` 或 `□`→`X` 恢復；`○` 維持 `ESTOP`） |
| **L2 / R2 類比板機** | 軀幹高度調整 | 發布至 `/go2/posture_cmd` (`0.15m ~ 0.38m`，`quad-sdk` 未訂閱，A 版無動作) |
| **十字鍵 (D-pad)** | Pitch / Roll 微調 | 發布至 `/go2/posture_cmd`（`quad-sdk` 未訂閱，A 版無動作） |

---

## 🚀 快速開始

### 1. 系統需求
- **作業系統**：Ubuntu 22.04 LTS 或 24.04 LTS
- **Docker**：已安裝 Docker 與 NVIDIA Container Toolkit (GPU 支援)
- **手把**：PS4 DualShock 4 手把（USB 或 藍牙連接）

### 2. 下載子模組
```bash
git submodule update --init --recursive
```

### 3. 一鍵建構與啟動
專案提供便捷的 `run.sh` 腳本：

```bash
# 建構 Docker 映像 (基於 ROS 2 Jazzy + Gazebo Harmonic)
./run.sh build

# 編譯工作空間
./run.sh compile

# 啟動 Gazebo Clean World 模擬
./run.sh sim

# 啟動 PS4 手把遙控與模擬
./run.sh teleop

# 進入容器終端機
./run.sh bash

# 執行自動化行為測試
./run.sh test
```

---

## 🧪 自動化測試

專案內建 7 項行為驗收測試，可在容器內執行：

```bash
./run.sh test
```

測試涵蓋：
1. **TEST 1: 靜態站立穩定性**（5 秒內 Z 座標標準差 < 3mm，傾角 < ±2°）
2. **TEST 2: 站立 Z 軸震盪檢查**（實際未注入自由落體墜落，檢查 range < 20mm）
3. **TEST 3: Trot 前進測試**（vx=0.3m/s 穩定行走 5 秒）
4. **TEST 4: 全向移動測試**（側移、後退、原地旋轉位移驗證）
5. **TEST 5: 平衡穩定度檢查**（實際未注入外部 20 N 側向衝量）
6. **TEST 6: 坐下站起循環**（STAND ↔ SIT_DOWN 循環）
7. **TEST 7: 緊急停止反應時間**（ESTOP 煞停時間 < 0.5 秒）

---

## 📂 專案架構

```
go2-quadruped-control/
├── docker/
│   └── Dockerfile              # ROS 2 Jazzy + Gazebo Harmonic 映像檔
├── docker-compose.yml          # Docker Compose 設定檔
├── run.sh                      # 一鍵建構、編譯與啟動腳本
├── docs/
│   └── INTEGRATION.md          # 與城市模擬專案整合指引
├── src/
│   ├── quad-sdk/               # CMU quad-sdk 核心控制堆疊 (devel_ros2)
│   └── go2_sim/                # Go2 自研模擬與遙控套件
│       ├── package.xml
│       ├── setup.py
│       ├── config/
│       │   └── ps4_go2.config.yaml   # PS4 手把映射設定
│       ├── launch/
│       │   ├── go2_clean.launch.py   # 平坦世界模擬啟動
│       │   └── go2_teleop.launch.py  # 手把遙控整合啟動
│       ├── worlds/
│       │   └── clean_world.sdf       # 500Hz 過阻尼平坦世界
│       ├── go2_sim/
│       │   └── teleop_mapper.py      # 手把與 FSM 行為映射節點
│       └── test/
│           └── test_go2_behaviors.py # 7 項自動化行為驗證
└── README.md
```

---

## 🔗 整合介面

詳細介面定義請參閱 [docs/INTEGRATION.md](docs/INTEGRATION.md)。
- 輸入：`/cmd_vel`, `/go2/fsm_cmd`, `/go2/posture_cmd`
- 輸出：`/odom`, `/imu`, `/joint_states`, `/go2/fsm_state`, `/go2/telemetry`
