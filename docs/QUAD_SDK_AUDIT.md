# quad-sdk 原版狗稽核（2026-12-15，更正版）

> 更正：本文件初版宣稱 pin 的 quad-sdk 是 ROS 1 式、無 Go2，經 GitHub API
> 直接查 pin commit 目錄後證實**錯誤**，以下為更正後事實。

## 事實（查 submodule pin cd220bbd 目錄）
- `quad_utils/launch/` 有 `quad_gazebo.py`、`planning.py` 等 24 個 ROS 2 launch .py
- `quad_utils/config/` 有 `go2.yaml`（另有 a1/a2/b2/go1/go2w/spot 等）
- `quad_simulator/` 有 `go2_description/`（另有 go1/go2w/a1/a2/b2/spot 等）
- 套件：nmpc_controller、local_planner、global_body_planner、robot_driver、
  quad_msgs、body_force_estimator 等，即 CMU quad-sdk 的 ROS 2 版

結論：**A 版不需要移植**，它本來就是 ROS 2 + Go2。`go2_clean.launch.py`
include 的檔案都存在。

## 還沒驗證的
1. Docker 映像建置與 colcon 編譯（本 VM 無 Docker、網路慢、RAM 7GB，
   需在 Kenny 機器執行 `./run.sh build`）
2. launch 參數是否與 quad_gazebo.py/planning.py 的宣告一致
   （robot_name/init_pose 曾發現寫死，見 PLAN.md 現況）
3. teleop 發的 `/robot_1/control/mode` 是否有消費者、模式定義是否正確
4. 實際站立/行走（需 GPU 機器看 gz 畫面 + 手把）

## preflight
`./run.sh` 的 preflight 檢查 submodule 已 init 且上述檔案存在，
缺件先退出不建映像；邏輯正確，保留。

## 移植評估結論
不需移植。下一步是在有 Docker 的機器建映像、編譯、啟動，
把 log/畫面回報後調 launch 參數與 teleop 對接。
