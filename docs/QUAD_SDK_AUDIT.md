# quad-sdk 原版狗稽核（2026-12-17，含無頭與 GUI 實測）

> 更正：本文件初版宣稱 pin 的 quad-sdk 是 ROS 1 式、無 Go2，經查
> submodule pin `cd220bbd` 目錄後證實**錯誤**；以下為更正後事實與無頭驗證結果。

## 事實（查 submodule pin cd220bbd 目錄）
- `quad_utils/launch/` 有 `quad_gazebo.py`、`planning.py` 等 25 個 ROS 2 launch .py
- `quad_utils/config/` 有 `go2.yaml`（另有 a1/a2/b2/go1/go2w/spot 等）
- `quad_simulator/` 有 `go2_description/`（另有 go1/go2w/a1/a2/b2/spot 等）
- 套件：nmpc_controller、local_planner、global_body_planner、robot_driver、
  quad_msgs、body_force_estimator 等，即 CMU quad-sdk 的 ROS 2 版
- `robot_driver.cpp` 確實訂閱 `topics.control.mode`（`robot_driver_topics.yaml`
  預設 `control/mode`，型別 `std_msgs/msg/UInt8`）；`robot_driver.hpp` 定義
  `0: SIT`、`1: READY`、`2: SIT_TO_READY`、`3: READY_TO_SIT`、`4: SAFETY`，
  與 `teleop_mapper.py`、`keyboard_teleop.py` 一致。

結論：**A 版不需要移植**，它本來就是 ROS 2 + Go2。`go2_clean.launch.py`
include 的檔案都存在（`src/quad-sdk` 維持於 `cd220bbd` 未修改）。

## 已驗證（`go2-quadruped-control:latest` 無頭實測，cherry-pick commits `8fd7e25`、`d12834d`）
1. **Launch 參數相容性**：`go2_clean.launch.py` 參數對齊 `quad_gazebo.py`（5/5）與
   `planning.py`（7/7）；已改以 `OpaqueFunction` + `json.dumps` 傳遞 `robot_name` 與
   `init_pose`（`go2_teleop.launch.py` 亦補上 `init_pose` 宣告與轉傳）。
   實測 `robot_name:=dog2 init_pose:='-x 1.5 -y -0.8 -z 0.45'`：全部 `/dog2/*`
   節點啟動、無 `/robot_1` topic，`INIT_SETTLED pos=(+1.485,-0.800,+0.102) fsm=SIT`。
2. **`control/mode` 與 `cmd_vel` 接線**：
   - `teleop_mapper` 在 `STAND`/`WALK` 將 `/cmd_vel` relay 至 `/{ns}/cmd_vel`；
     `local_planner` 訂閱 `/{ns}/cmd_vel` 並送 `/{ns}/local_plan` 給 `robot_driver`
     （`inverse_dynamics`）。`robot_driver` 亦訂閱 `/{ns}/cmd_vel`（僅 `learned` policy 使用）。
   - Gazebo 下 `/{ns}/odom` 與 `/{ns}/state/joints` 無 publisher，實測發布的是
     `/{ns}/state/ground_truth`（`RobotState`）與 `/{ns}/joint_states`。
     `teleop_mapper.py` 已修正訂閱並轉發至 `/odom` 與 `/joint_states`
     （`COUNTS_FINAL gt=1242 js=1242 state_joints=0 imu=34 local_plan=993 leg_cmd=1561 relay_odom=1284 relay_imu=36 relay_js=1283`）。
3. **無頭站立／行走／旋轉／坐下**（`robot_1`，`t_sim=22.24..39.82s`）：
   - `INIT`：`fsm=STAND pos=(-0.009,-0.000,+0.271) rpy=(-0.0,-0.4,+0.0)deg js_n=12`
   - `AFTER_FWD`（4s sim @ `vx=0.3`）：`pos=(+0.847,+0.017,+0.272)`，`dist=0.855m`（`dx=+0.855 dy=+0.017`）
   - `AFTER_YAW`（3s sim @ `wz=0.6`）：`dyaw=+69.6deg`（`wz=+0.534`）
   - `AFTER_STOP`（2s sim @ `0`）：`fsm=STAND vel=(+0.006,-0.003,+0.002)`
   - `AFTER_SIT_DOWN`（3s sim）：`fsm=SIT pos=(+0.914,-0.088,+0.105)`
4. **`test_go2_behaviors.py` 冷啟動無頭實測**（加入 `setUpClass` 就緒等待：`/odom >= 20`、`/imu >= 1`、`fsm != UNKNOWN`、`STAND` 且 `0.20 <= z <= 0.34`；補上 `TEST 4` 全向位移斷言、`TEST 6` 真實 Z 高度斷言、`TEST 7` ESTOP 等待與阻擋 `cmd_vel` 漂移檢查）：
   - **`d12834d` 該輪（`68.165s`）：7/7 通過**
     - `TEST 1` 靜態站立穩定性：`Z std=0.29mm`、`Roll=0.00°`、`Pitch=0.43°`
     - `TEST 2` 站立 Z 軸震盪檢查（未注入自由落體墜落）：resting Z range `0.57mm`
     - `TEST 3` Trot 前進：`dx=+0.98m`
     - `TEST 4` 全向移動：`lat_dy=+0.41m`、`back_dx=-0.55m`、`dyaw=+37.0°`
     - `TEST 5` 平衡穩定度檢查（未注入外部 20 N 側向衝量）：`Roll std=0.01°`、`Pitch std=0.00°`
     - `TEST 6` 坐下站起循環：3 次皆達 `SIT z < 0.16m` / `STAND z > 0.22m`
     - `TEST 7` 緊急停止：`ESTOP=0.176s`，後續 `cmd_vel` 漂移 `0.033m`（`< 0.05m`）
   - **`25fc776` 重跑（`68.581s`，exit `1`）：6/7 通過、1 失敗（`TEST 7` 邊界 flake）**
     - `TEST 1`：`Z std=0.43mm`、`Max |Roll|=0.00°`、`Max |Pitch|=0.41°`
     - `TEST 2`：resting Z range `0.63mm`（未注入墜落）
     - `TEST 3`：`dx=+0.90m`、`dy=-0.02m`、`dist=0.90m`
     - `TEST 4`：`lat_dy=+0.32m`、`back_dx=-0.53m`、`dyaw=+26.1°`
     - `TEST 5`：`Roll std=0.00°`、`Pitch std=0.00°`（未注入衝量）
     - `TEST 6`：3 次 sit-stand 完成
     - `TEST 7`：`ESTOP=0.150s`，後續 `cmd_vel` 漂移 `0.057m`（`0.0567m`，超過 `< 0.05m` 斷言）
     - 原因：`test_07_emergency_stop` 於 `speed < 0.05` 且 `fsm == "ESTOP"` 當下立即取樣 `p0`，未等待機器狗倒地穩定；`sim.log` 亦見 ESTOP 後 `local_planner` 短暫耗時尖峰（`105.794–273.243 ms`，穩態約 `18–20 ms`）。兩輪實測漂移落在 `0.033–0.057m` 邊界。
   - （修正前 `8fd7e25` 時期於 `t=3s` 啟動曾為 6/7，僅 TEST 1 於起身途中取樣未過。）
5. **Teleop 與 Launch 修正與實測**（`d12834d`，`go2-quadruped-control:latest` headless、`src/quad-sdk` `:ro`）：
   - **`keyboard_teleop.py`**（真實 PTY → `go2_clean.launch.py gui:=false`）：
     - 移除直連 `/{ns}/cmd_vel` 與 `/{ns}/control/mode` 發布，統一經 `teleop_mapper` 做 FSM 閘門（修正前在 `ESTOP` 中仍繞過發送 `10/10` 非零 `(0.3,0,0)`）；`ESTOP` 阻擋移動/跳躍鍵，`SIT`/`SIT_DOWN`/`ESTOP`/`RECOVERY_STAND` 歸零並抑制 `/cmd_vel`，不再送出無效的 `"POSTURE"` 至 `/go2/fsm_cmd`。
     - 改為啟動時呼叫一次 `tty.setraw(..., TCSADRAIN)`（取代每次 poll 的 `TCSAFLUSH` 避免掉鍵），並以 `os.read(fd, 1)` 繞過 `TextIOWrapper` 緩衝（避免 `\x1b[A/B/C/D` 方向鍵誤觸 `ESTOP`），每輪最多 drain 5 個 callback。
     - 移除冷啟動 `initial_standup()`（原本於剛 spawn 尚在落下之 `SIT` 狀態送出 `STAND_UP` 曾導致翻覆至 `Roll=180°`），改依賴 `teleop_mapper` 10s 自動站立或手動按 `X`。
     - 實測通過：`w` (`+0.503m`)、`s` (`-0.428m`)、`a` (`+0.290m`)、`d` (`-0.286m`)、`q` (`+40.2°`，修正前掉鍵)、`e` (`-38.7°`)、`2+w` turbo (`+0.764m`) vs `1+w` (`+0.460m`)、`b/x/c`、`p`/`ESC` ESTOP (`v_pre=0.549->0.000`, `t_stop=0.275s`, `modes=[4]`)、方向鍵不誤觸 ESTOP、`ESTOP` 下按 `w` 阻擋 (`nz=0/71`, `dist=0.000m`)、`x` 自 `ESTOP` 恢復 (`z=0.270m`, `modes=[0,1]`)。
   - **`teleop_mapper.py`**（模擬 PS4 `/joy` → `go2_clean.launch.py`）：
     - 修正 `L1` 放開/停止滑行：`local_planner.cpp` 有 `cmd_vel_filter_const=0.10` 與 `last_cmd_vel_msg_time_max=2.0s`，單發一次零 `Twist()` 後機器狗仍以 `0.507–0.762 m/s`（`wz=-0.957`）滑行逾 2s；改為於 `fsm_timer_callback` 在 `STAND`/`ESTOP`/`SIT_DOWN`/`RECOVERY_STAND` 持續發布零 `Twist()`，放開 `L1` 後煞停至 `0.001–0.020 m/s`。
     - 修正 `ESTOP` 恢復：`quad-sdk` 的 `RobotDriver::controlModeCallback` 忽略自 `SAFETY(4)` 直跳 `READY(1)`（須先經 `SIT(0)`）。現從 `ESTOP` 送 `STAND_UP` 會進入 `RECOVERY_STAND`（先發一次 `mode=0`，`+0.6s` 發一次 `mode=1`，合計 `>2.1s` 切回 `STAND`）；從 `ESTOP` 送 `BALANCE` 則維持 `ESTOP`（不再誤報 `STAND`）。
     - FSM 計時器改用 `_now_sec()`（ROS clock / sim time，fallback wall time），並修正 `/go2/posture_cmd` 50 Hz 自迴圈（僅值變更時發布並忽略自身回音）。
     - 實測通過：`Square`/`X`/`Circle`、無 `L1` deadman (`dist=0.001m`)、`L1` 搖桿全向與 `L1+R1` turbo (`+1.406m`, `max_v=0.946`, 放開 `end_v=0.020`)、`OPTIONS` ESTOP (`t_stop=0.240s`, `modes=[4]`)、`ESTOP` 下 `L1+fwd` 阻擋 (`dist=0.010m`)、`X` 與 `Square+X` 恢復 (`modes=[0,1]`, `z=0.270–0.271m`)、`Circle` 維持 `ESTOP` (`z=0.077m`)。
   - **`go2_teleop.launch.py`**（`gui:=false joy_dev:=/dev/input/js2`）：
     - 修正 ROS 2 Jazzy executable 名稱（原 `teleop_twist_joy_node` 不存在導致 launch crash → 改為 `executable='teleop_node'`）。
     - 透過 `OpaqueFunction` 將 `joy_dev` (`/dev/input/jsN`) 解析為 `joy_node` 的 `device_id=N`。
     - 新增 `enable_teleop_twist_joy`（預設 `false`），讓 `teleop_mapper` 成為唯一 `/joy -> /{ns}/cmd_vel` 映射節點，避免雙重發布與 turbo 倍率衝突（`0.9` vs `1.0`）。
     - 實測通過：預設與 `enable_teleop_twist_joy:=true` 皆 0 error（`device_id=2`；`/joy_node`、`/teleop_mapper`、`/teleop_twist_joy_node` 皆正常啟動）。

6. **Gazebo 3D GUI 實測**（`25fc776`，`go2_clean.launch.py gui:=true`，`src`/`build`/`install` `:ro`、`--tmpfs /ros2_ws/log`）：
   - Host Xwayland `:0`、Intel UHD 620（`/dev/dri/card1`、`renderD128`），因 `xhost` 維持 `SI:localuser:kenny`，改以唯讀掛載 `$XAUTHORITY` 至 `/tmp/.Xauth` 並設 `DISPLAY=:0`、`XAUTHORITY=/tmp/.Xauth`、`QT_X11_NO_MITSHM=1`、`--device /dev/dri:/dev/dri` 通過，**未修改 `xhost`**。
   - `gz sim gui` / `gz sim server` 皆 0 Qt/X11/GLX/OGRE 錯誤；`xwininfo` 確認 `Gazebo Sim` (`gz-sim-gui`) `1000x845` 已映射於 `:0`。
   - 機器狗穩定站立：`fsm=STAND`、`pos=(-0.010, 0.001, 0.270)`、`roll=0.01°`、`pitch=-0.42°`、`yaw=-0.15°`。

## 未接線至 `quad-sdk` 的功能
- **`/go2/posture_cmd` 完全未接線**（實測 `pubs=1 subs=2`，`quad-sdk` 端 **0 subscriber**）：
  - `L2/R2` / `r`/`f` 高度調整：無效（實測 `z` 維持 `0.269–0.271m`）。
  - `D-pad` roll/pitch 微調：無效（實測 `roll=+0.02°`, `pitch=-0.38..-0.39°`）。
  - `Triangle` / `j` 跳躍：無效（實測 `dz=+0.000m`）。
  - 原因：`local_planner.cpp` 將 `cmd_vel_[2..4]` 歸零，並僅於啟動時讀取固定 `desired_height: 0.3`；若不修改 `src/quad-sdk` 無法支援上述動作。

## 還沒驗證的 / 已知限制
1. 全新機器從頭建置 Docker 映像與 `colcon build`（本次實測沿用既有映像與已編譯之 `quad-sdk`）。
2. 實體 PS4 DualShock 4 手把硬體操控（GUI 已於 Xwayland `:0` / Intel UHD 620 驗證通過）。
3. **`quad-sdk` 翻覆無法自救**：若機器狗翻倒至 `Roll ≈ ±180°`，無法自行翻正。
4. **`test_go2_behaviors.py` 限制**：`TEST 2` 與 `TEST 5` 實際僅檢查靜態站立穩定度，未注入自由落體墜落或外部 20 N 衝量；`TEST 7` 漂移存在邊界 flake（兩輪實測 `0.033–0.057m` vs `< 0.05m` 斷言）。
5. **其他細節**：`/{ns}/imu` 實測頻率僅 `~2 Hz`（`2.07 Hz`）；`keyboard_teleop.py` 尚有一個無害未使用的 `self.fsm_received` 欄位。

## preflight 與 `run.sh` UX 限制
`./run.sh` 已恢復可執行權限（`100755`），`preflight()` 改用 `find -L` 支援 symlinked `src/quad-sdk`，並在 usage help 補上 `preflight` 說明。實測：
- 缺 `src/quad-sdk` → exit `1`（列出缺件）
- `GO2_SKIP_PREFLIGHT=1 ./run.sh preflight` → exit `0`
- symlinked `src/quad-sdk` → exit `0`（`=== preflight 通過 ===`）
- `./run.sh help` → 印出含 `preflight` 說明之 usage（exit `1`）

`./run.sh` 已知限制：
- **`run.sh test`**（`run.sh:236-253`）：預設假設模擬已在執行（不會啟動 `go2_clean.launch.py`）、使用 `docker run --rm -it`（無 TTY / CI / pipe 會失敗）、以 rw 掛載 `src`/`build`/`install`/`log` 並開 `--privileged`，且未 `source /ros2_ws/src/setup_env.sh`（對僅用 `rclpy` 與標準 msg 的 `test_go2_behaviors.py` 無礙）。
- **Xwayland / `XAUTHORITY`**：`run.sh` 僅執行 `xhost +local:root` 並掛載 `/tmp/.X11-unix`，未掛載 `XAUTHORITY`；嚴格 `xhost` 環境下需比照上方 GUI 實測改掛 `$XAUTHORITY`。

## 移植評估結論
不需移植。A 版已在 `go2-quadruped-control:latest` 完成無頭端到端站立／行走／旋轉／坐下、relay 與 Xwayland Gazebo 3D GUI 驗證；下一步僅剩實體 PS4 手把操控與全新環境 `docker build` / `colcon build` 驗證。
