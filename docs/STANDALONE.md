# Standalone Go2（無 ROS 2 版）

自建 SDF 機器狗 + 步態控制器，不依賴 quad-sdk submodule 與 ROS 2，
只要 gz-sim 8.x（Gazebo Harmonic）與能 import `gz.transport13` 的 Python。

## 啟動
```bash
./run_standalone.sh                 # 開 gz GUI + 步態控制器
./run_standalone.sh --headless-test # 無頭全套行為測試（walk/posture/jump）
python3 src/go2_sim/scripts/sim_test.py stairs  # 樓梯場景（已知不穩定）
```

## 控制 topic（gz transport）
| Topic | 型別 | 說明 |
|---|---|---|
| `/model/go2/cmd_vel` | Twist | vx/vy/yaw 速度命令 |
| `/model/go2/posture` | Double | 身體高度 m；負值 = 趴下（0.20 蹲、0.32 站） |
| `/model/go2/jump` | Double | 送 1 觸發跳躍狀態機 |
| `/model/go2/gait` | Double | 0 = trot、1 = walk（四拍，樓梯用） |
| `/model/go2/imu` | IMU | 姿態回饋來源 |

範例：`gz topic -t /model/go2/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.5}'`

## 檔案
- `src/go2_sim/models/go2/` — SDF 模型（12 軸、真實限位/扭矩、IMU、PD 位置控制）
- `src/go2_sim/scripts/gait_controller.py` — trot/walk 步態、IK、跳躍狀態機（`GO2_*` env 調參）
- `src/go2_sim/scripts/sim_test.py` — in-process headless 驗證
- `src/go2_sim/worlds/standalone_world.sdf` — 平地世界

## 已驗證（gz-sim 8.16 headless）
前進 0.57 m/s、後退、側移、旋轉、蹲 z=0.217、趴 z=0.112、站 z=0.339、
跳 apex z≈0.53；spawn 進關新路世界（guanxin_city）走 6s 前進 2.60m 不倒。
樓梯（0.08m/階）曾到頂但不穩定，位置控制步態已知限制，需力控/WBC 才穩。

## 與 quad-sdk 原版的關係
原版（Unitree Go2 + NMPC/WBC）在 `src/quad-sdk` submodule，走 `./run.sh` + ROS 2。
兩版並存：standalone 適合快速玩/整合測試，原版適合正式控制研究。
