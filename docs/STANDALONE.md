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
./run_standalone.sh                 # 開 gz GUI + 步態控制器（啟動時暫停，需按 Play 或 service 解除）
./run_standalone.sh --headless-test # 無頭全套行為測試（walk/posture/jump/jump_crouch/watchdog）
python3 src/go2_sim/scripts/sim_test.py stairs  # 樓梯場景（已知不穩定，RESULT FELL）
```

> **啟動與互動操作注意**：
> - `run_standalone.sh` 執行 `gz sim .../standalone_world.sdf` **未加 `-r`**，GUI 啟動時模擬為**暫停狀態**，需按左下角 Play，或呼叫 `gz service` `/world/go2_standalone/control`（`pause: false`）才開始步進。
> - repo **未內建 B 版互動式鍵盤 teleop 腳本**；操作僅透過下方 `gz.transport13` topics（不建議互動式單發 `gz topic -p`，見下方延遲與掉包說明）。
> - `run_standalone.sh` 可透過 `GO2_PYTHON` 環境變數指定 Python 執行檔（預設 `python3`）。

## 控制 topic（gz transport）
| Topic | 型別 | 說明 |
|---|---|---|
| `/model/go2/cmd_vel` | Twist | vx/vy/yaw 速度命令（含 `GO2_CMD_TIMEOUT` watchdog 與 `isfinite` 檢查） |
| `/model/go2/posture` | Double | 身體高度 m；負值 = 趴下（0.20 蹲、0.32 站） |
| `/model/go2/jump` | Double | 送 1 觸發跳躍狀態機（結束後還原跳躍前 `height_target`） |
| `/model/go2/gait` | Double | 0 = trot、1 = walk（四拍，樓梯用） |
| `/model/go2/imu` | IMU | 姿態回饋來源 |

範例：`gz topic -t /model/go2/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.5}'`

> **多行程 CLI 注意事項（`gz topic -p`）**：
> - 單次 `gz topic -p` 啟動耗時約 `0.933–0.936s`（大於預設 `0.5s` watchdog），重複呼叫會造成走走停停（例如 `fwd 0.6` 實際均速僅 `+0.11 m/s`）。
> - 單次 `gz topic -p` 因 discovery race 即使 `rc=0` 仍會靜默遺失約 **20–30%** 的指令（實測 `/model/go2/posture` 的 `0.20`、`0.05`、`-1.0`、`0.60` 等皆曾掉包）。
> - 長時間／可靠控制建議改用**常駐 `gz.transport13` publisher**（實測穩定不掉包）。

### 安全與行為細節（`gait_controller.py`，含 `8fa756d` 修正）
- **`GO2_CMD_TIMEOUT` watchdog**：預設 `0.5` s（設 `<= 0` 可停用）。`_cmd` callback 在收到指令時標記更新，由 `step(t)` 以當前控制時間（`sim_test.py` 為 sim time，`run()` 為經過的 wall time）記錄 `_cmd_t`；若超過 timeout 未收到新指令，自動將 `vx`、`vy`、`yaw` 歸零。
- **Yaw 方向修正（`8fa756d`）**：修正前 `fx` / `fy` 的 yaw 分量符號相反（`+yaw_eff*hy` / `-yaw_eff*hx`），造成 `+wz` 反轉向右轉（`wz=+0.8 -> -0.97 rad/s`），並使 `YAW_DAMP`/`YAW_HOLD` 變為正回饋。現已修正為 `-yaw_eff*hy` / `+yaw_eff*hx`，`+wz` 正確 CCW 左轉（`+0.89 rad/s`）。
- **正值姿態高度夾限（`8fa756d`）**：修正前送入 `0.60` 會超出腿長上限（`~0.39 m`），切回 `0.32` 須等約 1.5–2.0s 才開始下降。現已將正值 `posture` 夾限至 `[0.09, 0.39]`（負值仍代表趴下 `0.09`），超限指令切回後立即下降。
- **跳躍高度還原**：觸發跳躍時記錄跳前 `height_target`，於收尾恢復與完成時還原（例如從蹲姿 `h=0.20` 跳躍後回到 `h=0.20`，而非寫死 `0.32`）。
- **輸入防護與姿態保持**：`_cmd` / `_posture` / `_jump` / `_gait` 均以 `math.isfinite` 過濾 NaN/Inf；`YAW_HOLD` 與 `yaw_target` 更新已移出四腿迴圈，每個 `step()` 執行一次。

### 常用 `GO2_*` 環境變數
- `run_standalone.sh`：`GO2_PYTHON`（預設 `python3`）
- `gait_controller.py`：`GO2_CMD_TIMEOUT`（`0.5`s，`<=0` 停用）、`GO2_FREQ`（`2.0`）、`GO2_STRIDE_K`（`0.14`）、`GO2_LIFT`（`0.06`）、`GO2_SPLAY`（`0.06`）、`GO2_ROLL_K`（`0.10`）、`GO2_PITCH_K`（`0.10`）、`GO2_WALK_FREQ`（`1.2`）、`GO2_WALK_LIFT`（`0.13`）、`GO2_WALK_STRIDE_K`（`0.36`）、`GO2_WALK_ATT_K`（`0.25`）、`GO2_WALK_PHASE_ORDER`（`0`）、`GO2_WALK_ATT_CLAMP`（`0.06`）、`GO2_WALK_FX_BIAS`（`-0.03`）、`GO2_WALK_SPLAY`（`0.20`）、`GO2_WALK_DUTY`（`0.75`）、`GO2_YAW_DAMP`（`0.0`）、`GO2_YAW_HOLD`（`0.0`）、`GO2_ATT_RATE_K`（`0.0`）
- `sim_test.py`（`stairs`）：`GO2_TEST_GAIT`（`1`）、`GO2_TEST_HEIGHT`（`0.32`）、`GO2_TEST_CLIMB_SECS`（`12`）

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
`gz sdf -k src/go2_sim/models/go2/model.sdf` → `Valid.`（註：`gz sdf -k standalone_world.sdf` 會回 `rc=255` `Unable to find uri[model://go2]`，因 `gz sdf -k` 忽略 `GZ_SIM_RESOURCE_PATH`；`gz sim` 可正常載入。）

`./run_standalone.sh --headless-test`（`8fa756d` 修正後，exit 0，`RESULT UPRIGHT`）：
- `jump_crouch`：`apex=0.540`、`end_z=0.217`、`ok=True`
- `watchdog`（預設 `0.50s`）：`walk_dist=1.060`、`drift=0.000`、`ok=True`

`./run_standalone.sh --headless-test` 細項（`7d0fd85` 修正前 yaw 符號之舊基準；**更正**：舊紀錄 `yaw=+2.756` 實為 CW `-3.527 rad` 繞過 `-π` 之結果，非左轉）：
- `stand settle`: `x=-0.035 y=+0.000 z=0.339 roll=+0.000 pitch=-0.006 yaw=+0.000`
- `forward vx=0.6 6s`: `x=+3.153 y=-0.125 z=0.337 roll=+0.042 pitch=-0.043 yaw=-0.029`（stop `x=+3.251`）
- `backward vx=-0.5 4s`: `x=+1.270 y=-0.013 z=0.331 roll=+0.017 pitch=-0.020 yaw=-0.053`
- `lateral vy=0.4 4s`: `x=+1.434 y=+1.207 z=0.337 roll=+0.034 pitch=-0.030 yaw=-0.224`
- `yaw 0.8 4s`（**`8fa756d` 修正後**）：CCW 左轉 `+3.484 rad`（`-0.157 -> -2.956`；修正前為反向 CW `-3.527 rad` 繞過 `-π` 誤判為 `+2.756`）
- 姿態：`crouch h=0.20 z=0.217`、`lie h=-1 z=0.112`、`stand up h=0.32 z=0.339`
- 跳躍：`jump + recover 3s` `z=0.339`（`apex z=0.535`）
- 蹲姿跳躍：`jump_crouch` `apex z=0.538`、`crouch_z=0.217`、`end_z=0.217`、`height_target=0.200`、`ok=True`
- Watchdog（預設 `0.50s`）：`walk_dist=1.098`、`valid_before=True`、`held=True`、`zeroed=True`、`drift=0.000`、`ok=True`
- 另測 `GO2_CMD_TIMEOUT=0.2 sim_test.py watchdog`：`timeout=0.20s`、`walk_dist=0.985`、`zeroed=True`、`drift=0.000`、`ok=True`
- 另測最小環境自動 source `/opt/ros/jazzy/setup.bash`（exit 0，`RESULT UPRIGHT`，watchdog `walk_dist=1.115`、`drift=0.000`）

獨立多行程實測（`8fa756d`，`gz sim -s -r` + `gait_controller.py` 分離行程，常駐 `gz.transport13` publisher）：
- **`/model/go2/cmd_vel`（2.5s）**：`fwd +0.6` `bx=+1.210 (+0.48 m/s)`、`bwd -0.5` `bx=-0.913 (-0.35 m/s)`、`left +0.4` `by=+0.706 (+0.28 m/s)`、`right -0.4` `by=-0.723 (-0.29 m/s)`、`yaw +0.8` `dyaw=+2.239 (+0.89 rad/s)`、`yaw -0.8` `dyaw=-2.212 (-0.88 rad/s)`、`diag (0.4, 0.3)` `bx=+0.720 (+0.29 m/s), by=+0.588 (+0.23 m/s)`；發送端結束後 watchdog 煞停（`cum_bx=+0.2986m`），`nan`/`inf` 拒絕。
- **`/model/go2/posture`（含 `[0.09, 0.39]` 夾限）**：`0.20 -> z=0.217`、`-1.0 -> z=0.112`、`0.32 -> z=0.339`、`0.0/0.05 -> z=0.112`（夾限 `0.09`，回 `0.32` 立即恢復：`0.5s:0.177, 1.0s:0.238, 1.5s:0.298, 2.0s:0.339`）、`0.60 -> z=0.408`（夾限 `0.39`，回 `0.32` 立即下降：`0.5s:0.338, 1.0s:0.339`），`nan`/`inf`/`-inf` 拒絕。
- **`/model/go2/jump`（`RTF ~ 1.0`）**：`0`/`-1`/`nan`/`inf` 忽略；站姿 `0.339 -> apex 0.470–0.499 -> 0.339`、蹲姿 `0.217 -> apex 0.471–0.515 -> 0.217`。
- **`/model/go2/gait` 即時切換 `0 -> 1 -> 0`（`vx=0.5`）**：全程保持直立，但 `walk` 在平地上側向／偏航漂移與橫滾較明顯：
  - `trot 3.02s`: `+0.40 m/s`、`by=+0.075`、`dyaw=+0.131`、`|r|max=0.070`
  - `walk 3.81s`: `+0.48 m/s`、`by=+1.080`、`dyaw=+0.569`、`|r|max=0.174`
  - `trot 2.98s`: `+0.42 m/s`、`by=+0.087`、`dyaw=-0.030`、`|r|max=0.056`
  - `nan`/`inf` 拒絕。
- **Gazebo 3D GUI 實測（Xwayland `:0`）**：`standalone_world.sdf` + `gait_controller.py` 於 `go2-quadruped-control:latest`（Intel UHD 620 `/dev/dri`、`GZ_PARTITION=go2_standalone`、唯讀掛載 `$XAUTHORITY` 至 `/tmp/.Xauth`，未修改 `xhost`）實測確認：`Gazebo Sim` (`gz-sim-gui`) `1000x845` 已映射，0 Qt/X11/GLX/OGRE 錯誤；透過 `/world/go2_standalone/control`（`pause: false`）解除暫停後 `rtf=1.000`、`pos=(-0.035, -0.000, 0.339)`、`roll=-0.01°`、`pitch=-0.34°`、`yaw=-0.21°`。
- **視覺檢查（`ogre2` + `LIBGL_ALWAYS_SOFTWARE=1`）**：姿勢與幾何正確（直立、深色頭部朝 `+x`、膝關節向後彎、趴姿貼地）；小瑕疵為 hip 圓柱採直立擺放、腳掌球體無 `<visual>`。

## 渲染截圖（`docs/images/`）
| 站立（3/4） | 站立（側面） | 步行 trot（3/4） | 步行 trot（側面） |
|---|---|---|---|
| ![stand 3q](images/b_standing_3q.png) | ![stand side](images/b_standing_side.png) | ![walk 3q](images/b_walking_3q.png) | ![walk side](images/b_walking_side.png) |

| 蹲低（`0.20m`） | 趴下（`-1.0`） | 跳躍頂點（`z=0.515m`） | A 版 `quad-sdk` 站立 |
|---|---|---|---|
| ![crouch](images/b_crouching_side.png) | ![lie](images/b_lying_side.png) | ![jump](images/b_jump_apex_side.png) | ![a stand](images/a_go2_stand.png) |

已知限制與未重測項目：
- **`run_standalone.sh` 預設暫停且無內建互動式鍵盤 teleop**：`gz sim` 未加 `-r`（需按 Play 或呼叫 `/world/go2_standalone/control` `pause: false`），且 repo 未附 B 版互動式鍵盤腳本。
- **低 RTF 跳躍失敗**：在低 RTF（軟體渲染）環境下跳躍兩次皆翻覆（`z=0.101` 崩塌／`r=3.135, p=-1.31` 後空翻），主因 `gait_controller.py` 在 `run()` 中使用 wall time 而非 sim clock。
- **`gz topic -p` 單次 CLI 延遲與掉包**：單次呼叫耗時 `~0.933–0.936s`（大於預設 `0.5s` watchdog），且即使 `rc=0` 仍因 discovery race 靜默遺失約 20–30% 訊息。
- **與 A 版（`quad-sdk`）並存注意事項**：控制／感測 topic 零衝突，但 (a) 兩版皆在 `GZ_SIM_RESOURCE_PATH` 定義 `model://go2`（A 放前面會使 `standalone_world.sdf` 尋找 `go2_description/models/go2/go2.sdf` 而崩潰；B 放前面會使 `quad-sdk` 缺少 `dae/` mesh），(b) 兩版皆發布 gz `/clock`，同時開兩個 `gz sim` server 時需設定不同的 `GZ_PARTITION`。
- `sim_test.py stairs`（0.08 m/階）：exit 1、`RESULT FELL`（爬階時 `x=+0.326 y=+0.594 z=0.193 roll=-1.722`；已修正不再落入 `stand settle`），屬位置控制步態已知限制，需力控/WBC 才穩。
- `guanxin_city` 單一 Gazebo 步行（6s 前進 `2.60m`）由 PR 作者回報；因本 repo checkout 不含 `Hsinchu-Guanxin-Park`，尚未在此重測驗證。

## 與 quad-sdk 原版的關係
原版（Unitree Go2 + NMPC/WBC）在 `src/quad-sdk` submodule，走 `./run.sh` + ROS 2。
兩版並存：standalone 適合快速玩/整合測試，原版適合正式控制研究。
