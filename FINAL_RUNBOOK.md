# Car 1 最終操作版：保存地圖定位與平滑中心線循跡

分支固定使用 `feature/slam-race-ready`。以使用者回報於 2026-12-09 實車測試成功的 `9f2bb48` 為基準；成功的定位啟動參數確認包含 `ekf_frequency:=50.0`。本整理版將保存地圖定位的 EKF 預設設為 50 Hz，新增明確的自動／手動初始定位選項，保留成功的 MPPI、融合校正、地圖與路線檔案。

## 成功基準與保留檔案

正式路線在 `race_track/`，不用重新提取就能沿用。四個地圖／graph 檔案符合 `session.json` 的 SHA-256；CSV、預覽圖、報告與 session 的完整雜湊另記在 `docs/FINAL_BASELINE.json`。

```bash
cd ~/car2_ws
python3 scripts/verify_final_track.py
```

這項檢查驗證檔案一致性；不是允許車子啟動的安全判定。

| 項目 | 成功基準 |
| --- | --- |
| CSV | 無標頭 `x_m,y_m,yaw_deg`；155 個不同 waypoint，最後重複起點，共 156 列 |
| 方向／長度 | 逆時針；約 7.723 m |
| 最小中心點淨空下界 | 約 0.280 m；要求 0.225 m |
| 額外平滑尺度 | 0.45 m |
| 估計最大轉向角 | 32.72°；使用軸距 0.33 m 的三點曲率估計 |
| 報告的轉向檢查 | `false`；原設定門檻 0.26 rad，約 14.90° |
| 實車結果 | 使用者回報此路線與分支測試成功；本環境未獨立做實車驗證 |

現有 MPPI 從 CSV 取 `x,y`，用路段投影計算橫向誤差與沿線進度；第三欄 yaw 保留為路線切線資訊，不直接作為追蹤角度目標。這次平滑主要減少的是路徑的曲率尖峰與細碎折線。只改 yaw 數字，不能把一條尖角路徑變成可平順循跡的路徑。

橘點表示三點曲率估計超過設定門檻。實車可以在走廊內偏離中心線，所以「曾跑成功」不等於車能精確實現每個參考曲率；保留原報告的 false，不能為了消掉橘點隨意把門檻調大。

## 更新與建置

Mac 推送與車上／UTM 拉取都使用這一條分支。先停止執行中的相關程式，保留尚未提交的本地修改，再更新。

車上：

```bash
cd ~/car2_ws
git status --short
git fetch origin
git switch feature/slam-race-ready
git pull --ff-only origin feature/slam-race-ready
bash scripts/build_car.sh
```

`build_car.sh` 沿用原專案的 `~/f1tenth_ws/install/setup.bash` underlay；不要刪除原有硬體／ROS 環境。這次沒有更換 PyTorch、CUDA、馬達或 IMU 校正。

如果 MPPI 也在這台電腦執行，另載入原本可用的 ROS／PyTorch 環境後建置：

```bash
cd ~/car2_ws
colcon build --symlink-install --packages-select controller
source install/local_setup.bash
```

若 MPPI 在 Everett 的電腦上，該電腦也要更新同一分支並建置 `controller`；CSV 路徑使用那台電腦實際存在的檔案路徑。

## 啟動硬體

以下用實測的 Car 1，domain 51。Car 2 使用 `car2`、domain 52，但本次成功紀錄不代表 Car 2 的校正也已驗證。

車上獨立 SSH 視窗 1：

```bash
bash ~/car2_ws/scripts/car.sh car1 sensors
```

車上獨立 SSH 視窗 2：

```bash
bash ~/car2_ws/scripts/car.sh car1 teleop
```

已啟動的硬體不用重複開。定位前，上一份 mapping／fusion／localization 要先結束；車身放平並保持靜止，讓 IMU 校準完成。VESC 的 `publish_tf` 必須為 false，由 EKF 發布 `odom → base_link`。

## 初始定位：兩種方式選一個

### A. 車已放在保存地圖的原點及原朝向：送 `(0,0,0)`

車上獨立 SSH 視窗 3：

```bash
bash ~/car2_ws/scripts/car.sh car1 localization \
  graph:="$HOME/car2_ws/race_track/track" \
  auto_initial_pose:=true \
  initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0 \
  ekf_frequency:=50.0
```

SLAM 啟動、EKF 穩定後，自動發布一次 `/initialpose`。三個零指保存地圖中的 x、y、yaw；不是把目前任意擺放的位置重新定義為地圖原點。已知非零位置時，這三個參數也可以直接給實際數值；yaw 單位是 radians。

### B. 車放在其他位置：由 RViz 手動給位置與朝向

```bash
bash ~/car2_ws/scripts/car.sh car1 localization \
  graph:="$HOME/car2_ws/race_track/track" \
  auto_initial_pose:=false \
  ekf_frequency:=50.0
```

此模式不自動發布原點。等車上顯示 `SLAM is ready. Set the initial position...`，再在 RViz 使用 **2D Pose Estimate**：按住車子目前的地圖位置，往實際車頭方向拖曳後放開。手動模式強制等待 `/initialpose`，即使舊指令含 `require_initial_pose:=false` 也不會略過這個條件。若太早點選，待提示出現後重新點一次。

兩種方式都要在 RViz 確認 scan 貼合地圖牆壁，再開始循跡。重新給初始位置時，先停止控制器；重新定位後再啟動。

### UTM 本機開 RViz

這個視窗沒有 SSH 到車上，不要另開一份 SLAM。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
rviz2 -d ~/car2_replay_ws/src/f1tenth_control/rviz/slam_localization.rviz
```

UTM 的 `~/car2_replay_ws` 也須拉取同一分支，才會有相同 RViz 設定及文件。UTM、車與控制器電腦使用相同 domain，且能透過 DDS 互通、時鐘同步。

## 確認定位後啟動 MPPI

在有載入 ROS 且 domain 51 的終端機檢查：

```bash
ros2 topic echo /localization/ready --once
ros2 topic echo /localization/pose --once
```

應看到 ready=true，pose 的 frame 為 map，位置方向合理。ready 表示資料條件通過，不是定位誤差保證。保留定位視窗執行，另開控制器視窗：

```bash
source ~/car2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
ros2 run controller hardware_controller --ros-args \
  -p mode:=waypoint \
  -p waypoint_file:="$HOME/car2_ws/race_track/centerline_waypoints.csv"
```

只有一個自主控制器發布 `/drive`，不要同時跑 disparity 或第二份 MPPI。CSV 在啟動時載入；換檔案後重新啟動控制器。依現場已測通的手把／mux 方式切換控制權。

## 前面遇到的問題，現在處理到哪裡

| 問題 | 最終狀態與限制 |
| --- | --- |
| 中心線小彎／曲率尖峰 | 已加入全路段淨空檢查下的平滑；最後成功的檔案原樣保留。未證明所有轉彎都符合車輛幾何限制。 |
| `/map` 不發布，一直等 odom→laser | `9f2bb48` 已包含修正：檢查最新 TF 的時間戳，再往前找一個 scan period 的歷史，避免 `now−0.05 s` 比 EKF 最新樣本還新。仍要求樣本年齡約在 −0.05～0.20 s 內及融合健康。成功時使用 EKF 50 Hz，本整理版將保存地圖定位預設固定為 50 Hz。 |
| `map→base_link` 還沒出現 | 先確認融合、TF 歷史通過及 SLAM lifecycle active；未初始化時定位保持 blocked。這發生在 MPPI 讀 CSV 之前。 |
| SLAM `queue is full` | TF 啟動競態已有修正；但這個訊息也可能來自時鐘、缺 TF、掃描過快或 CPU 負載。沒有長時間新紀錄，不能宣稱所有 queue-full 成因都根治。 |
| MPPI 計算時間約 40 ms | 控制週期仍 50 ms，即 20 Hz。單次 40 ms 留約 10 ms 給其他工作；需要現場長時間／負載下量測，不能據此保證每次都準時。既有 CUDA Graph 保留。 |
| 靜止時 s_m 不變 | 正常：車不動時沿線進度不會增加，單看這件事不能判定定位壞掉。 |
| 搬車後重定位 | 已有成組保存／載入 graph 的流程；本版補齊自動原點與 RViz 手動初始位置兩種明確選項。 |
| 斷資料或資料過期 | 控制器原有 watchdog 保留，輸出零速；重新給初始位置也會要求停車等待定位。不能涵蓋電腦斷電、SIGKILL 等完全停止執行的情況。 |
| 起步太慢 | 成功分支已有 waypoint 專用取樣調整及低速代價，保留其數值；沒有再調 MPPI 速度或權重。`hardware_controller` 沒傳 CLI 權重時，會傳入 track_progress_weight=2.0，優先於 optimizer 內部的 8.0，現場若有額外參數應繼續保留。 |
| Servo clipping | 尚有模型／硬體範圍不一致：MPPI delta_lim=0.52 rad；提供的 servo 校正與 0.15～0.85 限制對應約 −0.263～+0.313 rad。未直接縮成 ±0.26，以免未經實車重測就改變已跑通的控制。這是仍需校正、讓預測與實際一致的項目。 |

`slam_pose` 保留基準版的靜止起步處理：在地圖 TF 尚未首次前進時，可以新 scan 的時間戳維持輸出該地圖姿態，讓靜止車能起步；這不是新的 SLAM 測量證明。開始移動前仍要確認 scan/map 對齊，不能把 ready 當作獨立定位品質認證。本版對再次初始定位會重設先前 TF 的進度狀態。

## 頻率不要混為一談

| 項目 | 本版設定／含義 |
| --- | --- |
| 保存地圖定位 EKF | 預設 50 Hz，依使用者確認的成功指令；可用 ekf_frequency 覆寫。 |
| 一般 fusion／mapping EKF | 原預設 20 Hz 保留，不把已測建圖設定一併改掉。 |
| 定位輸出 adapter | 20 Hz timer；實際新 pose 頻率受 TF／scan 更新影響，不會因 timer 而生出新測量。 |
| MPPI | timer=0.05 s、模型 dt=0.05 s，仍為 20 Hz。提高 EKF 不代表要把 MPPI 改成 50 Hz。 |
| 保存地圖 SLAM 處理間隔 | minimum_time_interval=0.1 s；另有位移／角度門檻，不代表每秒一定完成十次匹配。 |
| SLAM map→odom 發布週期 | 設定 0.02 s；發布 TF 不等於重新做一次掃描匹配。 |
| `/map` 更新 | localization 設定 1 s；佔據地圖不需要跟控制器一樣 20 或 50 Hz。 |
| LiDAR | 實際裝置與 topic 頻率要現場量測；不能由上述 EKF／TF 設定推算。 |

必要時在同一 ROS domain 分別量測，Ctrl+C 結束：

```bash
ros2 topic hz /scan
ros2 topic hz /odometry/filtered
ros2 topic hz /localization/pose
```

這三行分別執行，量到的是該終端機收到的 topic 頻率；不是 MPPI 的計算耗時。TF 排查使用 `timeout 30s ros2 run tf2_ros tf2_monitor odom laser`，留出 DDS discovery 與統計時間。靜態 base_link→laser 的舊 timestamp 不應直接當成整條鏈的通訊延遲。

## 將來換地圖時才重新提取

本次成功基準不用重跑。新地圖須使用同一次保存的 YAML／PGM／posegraph／data／session，先輸出到新目錄比較：

```bash
result_dir="$HOME/Downloads/car1_results/car1_session_20261209_134030"
python3 ~/car2_replay_ws/src/f1tenth_control/scripts/extract_centerline.py \
  "$result_dir/map/track.yaml" --output-dir "$result_dir/centerline_smooth"
xdg-open "$result_dir/centerline_smooth/centerline_preview.png"
cat "$result_dir/centerline_smooth/centerline_report.json"
```

這個路徑是本次已確認的 UTM 工作階段；新地圖要填新資料夾。`result_dir` 是終端機變數，換終端機後要重新設定。要替換路線時，複製 `centerline_smooth` 的 CSV／預覽／報告，而非舊 `centerline`，並與同源地圖／graph 一起傳回車上。保存好的實測基準應先保留，別讓一次重算取代它。

## 本次整理的驗證範圍

本機通過 101 項 ROS-independent 測試，涵蓋 TF 相對最新樣本的歷史查詢、自動／手動初始定位狀態、launch 參數接線、再次定位的狀態重設、中心線幾何、保存 session 與控制器 watchdog。另檢查 Python／shell 語法、patch 套用與成功 track 的檔案雜湊。

本環境沒有 ROS 2、車輛硬體或 PyTorch／CUDA，未執行 Jazzy launch、DDS、GPU 時序或新增手動模式的實車驗證。`9f2bb48` 的實車成功來自使用者回報；本次新增功能需要下次進場驗證。既有數值 waypoint 測試需要 ROS／PyTorch，未把它算成本機已通過項目。
