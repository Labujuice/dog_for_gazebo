# quad-sdk 原版狗稽核（2026-12-17，含容器無頭實測）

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

## 已驗證（`go2-quadruped-control:latest` 無頭實測，見 swarm commit `0f8a9cd`）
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
4. **`test_go2_behaviors.py` 冷啟動無頭實測**（於 `t=3s` 啟動，早於 auto-stand 完成）：
   6/7 通過（TEST 2 bounce `1.79 mm`、TEST 3 fwd `0.94 m`、TEST 4 omni ok、
   TEST 5 roll/pitch std `0.02°/0.11°`、TEST 6 3 sit-stand cycles ok、
   TEST 7 ESTOP `0.508 s`）；TEST 1 因在 `SIT->STAND` 起身途中取樣而失敗
   （`Z std: 38.51 mm`、`Max |Roll|: 0.31°`、`Max |Pitch|: 1.16°`）。

## 還沒驗證的 / 已知細節
1. 全新機器從頭建置 Docker 映像與 colcon 編譯（本次實測沿用既有映像與已編譯之 `quad-sdk`）。
2. GUI 畫面渲染與實體 PS4 DualShock 4 手把操控（另 `go2_teleop.launch.py` 宣告 `joy_dev`，但 `joy_node` 使用 `device_id: 0`）。
3. `test_go2_behaviors.py` 於完成 auto-stand 後重跑之 TEST 1 結果（本次僅驗證冷啟動 6/7）。
4. 其他已知細節：`keyboard_teleop.py` 同時發布 `/cmd_vel` 與 `/{ns}/cmd_vel`（保留相容 standalone，會繞過 `teleop_mapper` FSM 閘門）；`/{ns}/imu` 約 ~2 Hz；`teleop_mapper.py` FSM timer 用 `time.time()`，而 `auto_stand_timer` 用 `use_sim_time=true`。

## preflight
`./run.sh` 已恢復可執行權限（`100755`），`preflight()` 改用 `find -L` 支援 symlinked `src/quad-sdk`，並在 usage help 補上 `preflight` 說明。實測：
- 缺 `src/quad-sdk` → exit `1`（列出缺件）
- `GO2_SKIP_PREFLIGHT=1 ./run.sh preflight` → exit `0`
- symlinked `src/quad-sdk` → exit `0`（`=== preflight 通過 ===`）
- `./run.sh help` → 印出含 `preflight` 說明之 usage（exit `1`）

## 移植評估結論
不需移植。A 版已在 `go2-quadruped-control:latest` 完成無頭端到端站立／行走／旋轉／坐下與 relay 驗證；下一步是在有 GPU 與手把的環境驗證 GUI 與 PS4 遙控。
