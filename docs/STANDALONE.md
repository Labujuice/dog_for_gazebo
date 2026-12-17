# Standalone Go2（無 ROS 2 版）

自建 SDF 機器狗 + 步態控制器，不依賴 quad-sdk submodule 與 ROS 2，
只要 gz-sim 8.x（Gazebo Harmonic）與能 import `gz.transport13` 的 Python。

> 環境需求：本機 Gazebo Garden 7.9.0（僅有 `gz.sim7`，缺少 `gz.sim8` 與
> `gz.transport13`）無法執行；需在具備 `gz-sim 8.x` + `gz.transport13` 的環境執行
> （例如 `go2-quadruped-control:latest` 容器內，先 `source /opt/ros/jazzy/setup.bash`）。
> `run_standalone.sh` 若偵測不到 `gz.transport13`/`gz.sim8` 會嘗試自動 source
> `/opt/ros/jazzy/setup.bash`，否則 exit 1 並提示環境需求。
> 另注意 `guanxin_sim:latest` 缺少 Python `gz` bindings。

## 啟動
```bash
./run_standalone.sh                 # 開 gz GUI + 步態控制器
./run_standalone.sh --headless-test # 無頭全套行為測試（walk/posture/jump/jump_crouch/watchdog）
python3 src/go2_sim/scripts/sim_test.py stairs  # 樓梯場景（已知不穩定，RESULT FELL）
```

## 控制 topic（gz transport）
| Topic | 型別 | 說明 |
|---|---|---|
| `/model/go2/cmd_vel` | Twist | vx/vy/yaw 速度命令（含 `GO2_CMD_TIMEOUT` watchdog 與 `isfinite` 檢查） |
| `/model/go2/posture` | Double | 身體高度 m；負值 = 趴下（0.20 蹲、0.32 站） |
| `/model/go2/jump` | Double | 送 1 觸發跳躍狀態機（結束後還原跳躍前 `height_target`） |
| `/model/go2/gait` | Double | 0 = trot、1 = walk（四拍，樓梯用） |
| `/model/go2/imu` | IMU | 姿態回饋來源 |

範例：`gz topic -t /model/go2/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.5}'`

### 安全與行為細節（`gait_controller.py`）
- **`GO2_CMD_TIMEOUT` watchdog**：預設 `0.5` s（設 `<= 0` 可停用）。`_cmd` callback 在收到指令時標記更新，由 `step(t)` 以當前控制時間（`sim_test.py` 為 sim time，`run()` 為經過的 wall time）記錄 `_cmd_t`；若超過 timeout 未收到新指令，自動將 `vx`、`vy`、`yaw` 歸零。
- **跳躍高度還原**：觸發跳躍時記錄跳前 `height_target`，於收尾恢復與完成時還原（例如從蹲姿 `h=0.20` 跳躍後回到 `h=0.20`，而非寫死 `0.32`）。
- **輸入防護與姿態保持**：`_cmd` / `_posture` / `_jump` / `_gait` 均以 `math.isfinite` 過濾 NaN/Inf；`YAW_HOLD` 與 `yaw_target` 更新已移出四腿迴圈，每個 `step()` 執行一次。

## SDF 規格與 `const.xacro` 對照
`src/go2_sim/models/go2/model.sdf` 已通過 `gz sdf -k`（`Valid.`）：
- **扭矩上限**（`JointPositionController`，`JointForceCmd` 模式）：hip/thigh `±23.7` N·m、calf `±35.55` N·m（原 `±60`），對齊 Go2 真實規格。
- **關節速度上限**：hip/thigh `30.1` rad/s、calf `20.06` rad/s（原 `30`），對齊 Go2 真實規格。
- **PD 增益**：`p_gain=300`、`i_gain=0`、`d_gain=12`。
- **腿長**：`L1=L2=0.213` m，對齊真實 Go2。
- **仍屬簡化的幾何／慣量**：
  - `base` 碰撞／外觀盒 `0.70×0.31×0.20` m（另加頭部視覺盒 `0.12×0.16×0.12` m），對比 `const.xacro` 為 `0.3762×0.0935×0.114` m。
  - hip 與 thigh 原點合併於 `y=±0.142` m（真實為 `hip_offset_y 0.0465 + thigh_offset_y 0.0955`）。
  - `base` 質量 `6.921` kg、對角慣量 `(0.0245, 0.098, 0.107)`，無 CoM 偏移與慣性積（真實 CoM 為 `(0.021112, 0, -0.005366)`）。
  - 連桿質量／慣量簡化：hip `0.68`、thigh `1.15`、calf `0.35` kg（真實含 rotor/foot 分別為 `0.767`、`1.241`、`0.303` kg）。
  - 腳掌球體半徑 `0.022` m（真實 `0.02` m）；關節角度限位略微取整（`±1.047`、`-1.57..3.49`、`-2.72..-0.84` rad）。

## 檔案
- `src/go2_sim/models/go2/` — SDF 模型（12 軸、真實扭矩/速度限位、簡化幾何、IMU、PD 位置控制）
- `src/go2_sim/scripts/gait_controller.py` — trot/walk 步態、IK、跳躍狀態機、watchdog（`GO2_*` env 調參）
- `src/go2_sim/scripts/sim_test.py` — in-process headless 驗證（`tempfile` 建立並清理世界檔）
- `src/go2_sim/worlds/standalone_world.sdf` — 平地世界

## 已驗證（`go2-quadruped-control:latest`，`gz-sim 8.15.0` headless）
`gz sdf -k src/go2_sim/models/go2/model.sdf` → `Valid.`

`./run_standalone.sh --headless-test`（exit 0，`RESULT UPRIGHT`）：
- `stand settle`: `x=-0.035 y=+0.000 z=0.339 roll=+0.000 pitch=-0.006 yaw=+0.000`
- `forward vx=0.6 6s`: `x=+3.153 y=-0.125 z=0.337 roll=+0.042 pitch=-0.043 yaw=-0.029`（stop `x=+3.251`）
- `backward vx=-0.5 4s`: `x=+1.270 y=-0.013 z=0.331 roll=+0.017 pitch=-0.020 yaw=-0.053`
- `lateral vy=0.4 4s`: `x=+1.434 y=+1.207 z=0.337 roll=+0.034 pitch=-0.030 yaw=-0.224`
- `yaw 0.8 4s`: `x=+1.411 y=+1.323 z=0.338 roll=+0.029 pitch=-0.022 yaw=+2.756`（stop4 `yaw=+2.712`）
- 姿態：`crouch h=0.20 z=0.217`、`lie h=-1 z=0.112`、`stand up h=0.32 z=0.339`
- 跳躍：`jump + recover 3s` `z=0.339`（`apex z=0.535`）
- 蹲姿跳躍：`jump_crouch` `apex z=0.538`、`crouch_z=0.217`、`end_z=0.217`、`height_target=0.200`、`ok=True`
- Watchdog（預設 `0.50s`）：`walk_dist=1.098`、`valid_before=True`、`held=True`、`zeroed=True`、`drift=0.000`、`ok=True`
- 另測 `GO2_CMD_TIMEOUT=0.2 sim_test.py watchdog`：`timeout=0.20s`、`walk_dist=0.985`、`zeroed=True`、`drift=0.000`、`ok=True`
- 另測最小環境自動 source `/opt/ros/jazzy/setup.bash`（exit 0，`RESULT UPRIGHT`，watchdog `walk_dist=1.115`、`drift=0.000`）

已知限制與未重測項目：
- `sim_test.py stairs`（0.08 m/階）：exit 1、`RESULT FELL`（爬階時 `x=+0.326 y=+0.594 z=0.193 roll=-1.722`；已修正不再落入 `stand settle`），屬位置控制步態已知限制，需力控/WBC 才穩。
- `guanxin_city` 單一 Gazebo 步行（6s 前進 `2.60m`）由 PR 作者回報；因本 repo checkout 不含 `Hsinchu-Guanxin-Park`，尚未在此重測驗證。

## 與 quad-sdk 原版的關係
原版（Unitree Go2 + NMPC/WBC）在 `src/quad-sdk` submodule，走 `./run.sh` + ROS 2。
兩版並存：standalone 適合快速玩/整合測試，原版適合正式控制研究。
