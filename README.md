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
| 已驗證行為 | `go2-quadruped-control:latest`（`8fd7e25`、`d12834d`、`25fc776`）：無頭驗證通過 `robot_1` 站立/全向移動/旋轉/停止/坐下、`ESTOP` 急停與 `[0,1]` 恢復、`L1` 放開煞停、鍵盤（含方向鍵不誤觸 `ESTOP`）與模擬 PS4 `/joy`、`go2_teleop.launch.py`、`dog2` 自訂 `init_pose`。**GUI 已驗證**：`go2_clean.launch.py gui:=true` 於 Xwayland `:0`（Intel UHD 620 `/dev/dri`，`1000x845`，0 Qt/GLX/OGRE 錯誤）站立 `FSM=STAND`、`z=0.270`（掛載 `XAUTHORITY`，未改 `xhost`）。`test_go2_behaviors.py`：`d12834d` 冷啟動 **7/7 通過**（`68.165s`，`TEST 7` 漂移 `0.033m`），但 `25fc776` 重跑為 **6/7 通過、1 失敗**（`68.581s`，`TEST 7` 漂移 `0.057m` vs `< 0.05m` 門檻；因 `speed < 0.05` (`0.150s`) 當下立即取樣 `p0`、未等倒地穩定，屬邊界 flake；且 `TEST 2`/`TEST 5` 未注入墜落/衝量）。**不支援**：`/go2/posture_cmd`（`L2/R2`/`r`/`f` 高度、`D-pad` roll/pitch、`Triangle`/`j` 跳躍，0 `quad-sdk` subscriber）、翻覆自救；`/{ns}/imu` 約 `~2 Hz`（`2.07 Hz`）；尚待驗證：實體 PS4 手把硬體與全新 `docker build`/`colcon build`（見 [docs/QUAD_SDK_AUDIT.md](docs/QUAD_SDK_AUDIT.md)） | `gz-sim 8.15.0` headless（`8fa756d`）`RESULT UPRIGHT`：yaw 符號修正為 CCW（`+0.89 rad/s`）、正值 `posture` 夾限 `[0.09, 0.39]`；前進/後退/側移/旋轉/蹲/趴/站/跳/蹲姿跳躍(`apex=0.540`, `end_z=0.217`)/watchdog(`drift=0.000`)/`gait` `0->1->0` 即時切換（`walk` 平地漂移較大）皆直立通過。**GUI 已驗證**：`standalone_world.sdf` + `gait_controller.py` 於 Xwayland `:0`（`1000x845`，0 錯誤，`rtf=1.000`，`z=0.339`）；注意 `run_standalone.sh` 的 `gz sim` 未加 `-r`，啟動時為暫停狀態（需按 Play 或呼叫 `/world/go2_standalone/control` `pause: false`），且無內建互動式鍵盤 teleop 腳本。限制：單次 `gz topic -p` 延遲 `~0.93s` 且約 20–30% 掉包（建議常駐 `gz.transport13`）、低 RTF 下跳躍易翻覆（wall time）、樓梯 `RESULT FELL`（見 [docs/STANDALONE.md](docs/STANDALONE.md)） |

Standalone 版細節與渲染截圖見 [docs/STANDALONE.md](docs/STANDALONE.md)（圖檔位於 [docs/images/](docs/images/)，含 A 版 `a_go2_stand.png` 與 B 版 `b_*.png`）。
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
- **Docker**：已安裝 Docker 與 GPU 驅動支援（NVIDIA Container Toolkit，或 Intel/Mesa `/dev/dri`；GUI 已於 Intel UHD 620 / Xwayland `:0` 驗證）
- **手把**：PS4 DualShock 4 手把（USB 或 藍牙連接）

### 2. 下載子模組
```bash
git submodule update --init --recursive
```

### 3. 一鍵建構與啟動
專案提供便捷的 `run.sh` 腳本：

```bash
# A 版啟動前檢查（略過檢查可加 GO2_SKIP_PREFLIGHT=1）
./run.sh preflight

# 建構 Docker 映像 (基於 ROS 2 Jazzy + Gazebo Harmonic)
./run.sh build

# 編譯工作空間
./run.sh compile

# 預設啟動（start）：啟動 Gazebo 模擬與 WASD 鍵盤控制儀表板
./run.sh

# 單獨啟動 WASD 鍵盤控制儀表板（模擬需已啟動）
./run.sh keyboard

# 啟動 Gazebo Clean World 模擬
./run.sh sim

# 啟動 PS4 手把遙控與模擬
./run.sh teleop

# 進入容器終端機
./run.sh bash

# 執行自動化行為測試（需先另行啟動模擬，且需要互動式 TTY）
./run.sh test

# 一次執行 build -> compile -> start
./run.sh all
```

> **Xwayland / Wayland 顯示與 `run.sh test` 注意事項**：
> - `run.sh` 僅執行 `xhost +local:root` 並掛載 `/tmp/.X11-unix`（未掛載 `XAUTHORITY`）；若桌面 Xwayland 限制 `xhost`（如 `SI:localuser:<user>`），建議以唯讀方式掛載 `$XAUTHORITY` 至 `/tmp/.Xauth` 並設定 `-e XAUTHORITY=/tmp/.Xauth`（避免放寬 `xhost`），並確認 `DISPLAY` 已設定。
> - `./run.sh test` **不會自行啟動 Gazebo**，須先另開模擬，且腳本內含 `docker run --rm -it`（無 TTY / CI / pipe 會失敗），另以讀寫模式掛載 `src`/`build`/`install`/`log`、`--privileged`，且未 `source /ros2_ws/src/setup_env.sh`（對僅用 `rclpy` 與標準 msg 的 `test_go2_behaviors.py` 無礙）。
> - **鍵盤操控按鍵**（`keyboard_teleop.py`，皆經 `teleop_mapper` 做 FSM 閘門）：`W/S` 前進/後退、`A/D` 左/右平移、`Q/E` 左/右轉、`SPACE` 煞停平衡、`X` 站立、`C` 坐下、`B` 平衡站立、`P`/`ESC` 急停（方向鍵已過濾不誤觸）、`1/2` 普通/Turbo 速度、`Ctrl+C` 結束；`R/F` 高度與 `J` 跳躍僅發布 `/go2/posture_cmd` / `/go2/fsm_cmd`，`quad-sdk` 未接線無動作。

---

## 🧪 自動化測試

專案內建 7 項行為驗收測試（`src/go2_sim/test/test_go2_behaviors.py`）；需先另行啟動模擬，再於有 TTY 的終端機執行：

```bash
./run.sh test
```

測試涵蓋（列印目標 vs 實際 `assert`）：
1. **TEST 1: 靜態站立穩定性**（5 秒內目標 Z 標準差 `< 3mm`、傾角 `< ±2°`；實際 assert `< 5mm`、`< 3°`）
2. **TEST 2: 站立 Z 軸震盪檢查**（實際未注入自由落體墜落，assert range `< 20mm`）
3. **TEST 3: Trot 前進測試**（`vx=0.3m/s` 行走 5 秒，assert body `dx > 0.50m`）
4. **TEST 4: 全向移動測試**（側移 `> 0.15m`、後退 `< -0.15m`、原地左轉 `> 15°`）
5. **TEST 5: 平衡穩定度檢查**（實際未注入外部 20 N 側向衝量，assert `Roll/Pitch std < 5°`）
6. **TEST 6: 坐下站起循環**（`STAND ↔ SIT_DOWN` 循環 3 次，驗證 `SIT z < 0.16m` / `STAND z > 0.22m`）
7. **TEST 7: 緊急停止反應時間**（目標 `< 0.5s`；實際 assert 煞停 `< 0.8s` 且 `ESTOP` 期間 `cmd_vel` 漂移 `< 0.05m`；**已知邊界 flake**：兩次冷啟動實測漂移分別為 `0.033m` 通過與 `0.057m` 失敗，因測試於 `speed < 0.05` 當下立即取樣 `p0`、未等倒地穩定，見 [docs/QUAD_SDK_AUDIT.md](docs/QUAD_SDK_AUDIT.md)）

---

## 📂 專案架構

```
go2-quadruped-control/
├── docker/
│   └── Dockerfile              # ROS 2 Jazzy + Gazebo Harmonic 映像檔
├── docker-compose.yml          # Docker Compose 設定檔
├── run.sh                      # A 版一鍵建構、編譯、preflight 與啟動腳本
├── run_standalone.sh           # B 版 Standalone Go2 啟動與無頭測試腳本
├── setup_env.sh                # 容器內環境變數設定腳本（同 src/setup_env.sh）
├── docs/
│   ├── INTEGRATION.md          # 與城市模擬專案整合指引
│   ├── QUAD_SDK_AUDIT.md       # A 版 quad-sdk 稽核與驗證紀錄
│   └── STANDALONE.md           # B 版 Standalone Go2 規格與驗證紀錄
├── src/
│   ├── setup_env.sh            # 容器內掛載用環境變數設定腳本
│   ├── quad-sdk/               # CMU quad-sdk submodule (pin cd220bbd, branch 0922_test)
│   └── go2_sim/                # Go2 自研模擬與遙控套件
│       ├── package.xml
│       ├── setup.py
│       ├── config/
│       │   └── ps4_go2.config.yaml   # PS4 手把映射設定
│       ├── launch/
│       │   ├── go2_clean.launch.py   # 平坦世界模擬啟動
│       │   └── go2_teleop.launch.py  # 手把遙控整合啟動
│       ├── models/go2/               # B 版 standalone Go2 SDF 模型
│       ├── scripts/
│       │   ├── gait_controller.py    # B 版 trot/walk 步態控制器
│       │   └── sim_test.py           # B 版 in-process headless 驗證
│       ├── worlds/
│       │   ├── clean_world.sdf       # A 版 500Hz 過阻尼平坦世界
│       │   └── standalone_world.sdf  # B 版平地世界
│       ├── go2_sim/
│       │   ├── teleop_mapper.py      # 手把與 FSM 行為映射 / relay 節點
│       │   └── keyboard_teleop.py    # WASD 鍵盤控制與終端 HUD 節點
│       └── test/
│           └── test_go2_behaviors.py # 7 項自動化行為驗證
└── README.md
```

---

## 🔗 整合介面

詳細介面定義請參閱 [docs/INTEGRATION.md](docs/INTEGRATION.md)。
- 輸入：`/cmd_vel`, `/go2/fsm_cmd`, `/go2/posture_cmd`
- 輸出：`/odom`, `/imu`, `/joint_states`, `/go2/fsm_state`, `/go2/telemetry`
