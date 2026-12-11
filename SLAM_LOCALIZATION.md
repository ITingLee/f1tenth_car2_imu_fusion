> 歷史流程參考：目前的最終操作步驟與驗證狀態以 [FINAL_RUNBOOK.md](FINAL_RUNBOOK.md) 為準。本文件保留舊版流程，可能包含舊分支、初始定位方式或測試狀態。

# 沿用已測試的 SLAM，輸出循跡用定位

**搬車／等待後重回賽道請改用 [RACE_DAY.md](RACE_DAY.md)。下列舊流程只適用於沒有重啟或搬車的同一段 mapping；新版已補上保存 pose graph 後重新定位。**

Branch：`feature/slam-localization`。只新增定位介面，不修改現有 SLAM、EKF、IMU 融合、中心線演算法或控制器。原本的 SLAM 流程已有測試經驗；新增的 pose 介面只做過本機測試，仍需實車驗證。

## 使用條件

適用於：**建圖 → 存圖 → 提取中心線 → 同一段 SLAM 工作階段內循跡**。從存圖到循跡，原本的 mapping launch 必須一直執行，不能 Ctrl+C 後重新開一份。這份 branch 不會把舊 YAML 地圖載回 SLAM，也不提供跨重啟的重定位。

新啟動的 SLAM 會建立自己的 map 座標；即使 CSV 檔名相同，也不能假設與舊圖座標對得上。跨重啟重用地圖，需要另外實作保存／載入 pose graph 的 SLAM localization，或使用 AMCL。

已建好的地圖與中心線須確認閉環、穩定且同源。如果後續 SLAM 閉環修正明顯改變地圖形狀或路線與牆壁的關係，要停止循跡，重新存圖與提取中心線；此 adapter 不會自動把舊 CSV 變形到新地圖。

## 介面

| 項目 | 說明 |
| --- | --- |
| `map → odom` | 既有 slam_toolbox 發布 |
| `odom → base_link` | 既有 EKF 發布 |
| `/odometry/filtered` | EKF 的 odom 座標里程計；不是 map pose |
| `/localization/pose` | 新增 `geometry_msgs/msg/PoseStamped`；frame=`map`，位置單位 m、方向 quaternion |
| `/localization/ready` | 新增 Bool；融合、EKF、scan 與 TF 的資料新鮮度檢查 |

`slam_pose` 讀取現有 TF，取得完整 `map → base_link`，保留 TF 的實際時間戳。它不會把 odom 的 `frame_id` 直接改成 map，也不會發布 TF 或任何駕駛指令。更新迴圈預設 20 Hz，只在 TF 時間戳更新時輸出新的 pose，實際頻率取決於來源 TF。這個頻率與 CSV 的 5 cm 取樣間距無關。

`ready=true` **不是定位誤差小的保證**。預設 EKF／TF 時效上限 0.3 秒、融合 heartbeat 與 scan 上限 0.5 秒；缺資料、過期、無效時間戳、錯誤 odom frame 或無法取得 TF 時會發布 false。若整個節點停止，false 也無法送出，所以 MPPI 必須另設 pose／ready 收不到時的 watchdog。這些條件沒有自動接進 Everett 的 MPPI。

## 1. 更新到 branch（先不要 merge）

先停止正在執行的控制器與 mapping；第一次更新後重新開始一段完整工作階段。此後依本文件保持 SLAM 執行。

UTM SSH 到車上，先確認工作目錄乾淨；有修改時保留並處理，不使用 `reset --hard`：

```bash
cd ~/car2_ws
git status --short
```

乾淨後：

```bash
git fetch origin
git switch feature/slam-localization
git pull --ff-only
bash scripts/build_car.sh
```

不需要新增 AMCL 套件。沿用既有 ROS 2 Jazzy、slam_toolbox、robot_localization 與硬體環境。

## 2. 照原本方式建圖

以下為 Car 1；sensors 或 teleop 已執行時，不重複啟動。

SSH 視窗 1：

```bash
bash ~/car2_ws/scripts/car.sh car1 sensors
```

SSH 視窗 2：

```bash
bash ~/car2_ws/scripts/car.sh car1 teleop
```

SSH 視窗 3：保持車身水平靜止，啟動原本已使用的融合／SLAM：

```bash
bash ~/car2_ws/scripts/car.sh car1 mapping \
  start_controller:=false \
  wheel_vx_sign:=-1.0
```

沿用同車已驗證的 IMU topic、單位及輪速正負號。Car 1 明確傳 `wheel_vx_sign:=-1.0`，不修改現有 profile 預設。手動建圖與方向確認依原本流程；不用 AMCL，也不用 2D Pose Estimate。

## 3. 啟動定位輸出

SSH 視窗 4：

```bash
bash ~/car2_ws/scripts/car.sh car1 slam_pose
```

它不會重開硬體、EKF 或 SLAM，只讀目前那一份資料。

## 4. 存圖、提取中心線，保持 SLAM 執行

車停好，另開 SSH 視窗：

```bash
bash ~/car2_ws/scripts/car.sh car1 save
```

**這次不要照舊手冊在存圖後停止 mapping**。記下印出的 `track.yaml` 路徑。

UTM 本機（未 SSH）：更新提取工具並下載地圖。第一行填現場車輛 IP，第三行填上一步印出的實際地圖資料夾；以下範例時間是佔位，必須替換：

```bash
car_ip=192.168.XX.XX
result_dir="$HOME/Downloads/car1_slam_follow/$(date +%Y%m%d_%H%M%S)"
remote_map=/home/orin/car2_ws/maps/car1_YYYYMMDD_HHMMSS
mkdir -p "$result_dir/map"
scp "orin@$car_ip:$remote_map/track.yaml" \
    "orin@$car_ip:$remote_map/track.pgm" "$result_dir/map/"
```

這裡只下載地圖，**不要複製仍在錄製中的 rosbag 當作已完成的 bag**。整次測試結束並停止 mapping，等待 rosbag 關閉後，再下載 bag。

UTM 提取工具副本也切到這個 branch（先確認乾淨）：

```bash
cd ~/car2_replay_ws
git fetch origin
git switch feature/slam-localization
git pull --ff-only
python3 src/f1tenth_control/scripts/extract_centerline.py \
  "$result_dir/map/track.yaml" --output-dir "$result_dir/centerline"
xdg-open "$result_dir/centerline/centerline_preview.png"
```

確認路線在可通行區域，報告的 `clearance_check_passed=true`。這仍不是車身完整 footprint 或最小轉彎半徑的驗證。CSV 保持 `x_m,y_m,yaw_deg`，無標頭、無速度欄，5 cm 目標取樣後平滑。

車上的 MPPI 尚未啟動時，傳回資料：

```bash
mkdir -p "$result_dir/race_track"
cp "$result_dir/map/track.yaml" "$result_dir/map/track.pgm" "$result_dir/race_track/"
cp "$result_dir/centerline/centerline_waypoints.csv" \
   "$result_dir/centerline/centerline_preview.png" \
   "$result_dir/centerline/centerline_report.json" "$result_dir/race_track/"
scp -r "$result_dir/race_track" "orin@$car_ip:~/car2_ws/"
```

## 5. UTM 開 RViz2，確認定位

UTM 本機、未 SSH 的視窗：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
rviz2 -d ~/car2_replay_ws/src/f1tenth_control/rviz/slam_localization.rviz
```

Car 2 改 domain 52，其他車上指令的 `car1` 也改成 `car2`，使用該車實際地圖與已驗證設定。UTM 必須能透過 DDS 看到車上的 topic；能 SSH 不代表 DDS 必然互通。

RViz 已設定 `Fixed Frame=map`、SLAM Map、Live Scan、SLAM Map Pose、TF。沒有 2D Pose Estimate 步驟，因為目前沿用正在建圖的 SLAM。

手動緩慢直行與轉彎，確認：車身 pose 隨實車移動，方向正確，scan 大致貼合地圖牆邊。車停下後 pose 不應無故大幅跳動。若地圖或定位異常，先停止循跡測試。

## 6. 查看輸出，交給 Everett

SSH 新視窗：

```bash
source /opt/ros/jazzy/setup.bash
source ~/f1tenth_ws/install/setup.bash
source ~/car2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
ros2 topic echo /localization/ready --once
ros2 topic echo /localization/pose --once
```

`ready` 應為 true，pose 的 `header.frame_id` 應為 `map`。也能直接查看既有 TF（Ctrl+C 結束）：

```bash
ros2 run tf2_ros tf2_echo map base_link
```

Everett 若已用 `map → base_link` TF，便可直接沿用該介面，不一定需要新增的 pose topic。若他需要 topic，可讀 `/localization/pose`，把 quaternion 轉為 yaw；CSV 的 yaw 則是 degrees。不能直接拿 `/odometry/filtered` 的 odom pose 與 map 座標 CSV 比較。

**是否需要改 MPPI，取決於他的程式目前讀 TF 或哪個 pose topic；本 branch 沒有取得或修改他的 branch，不能保證免改。**需要確認輸入、frame、時間戳、失聯／過期停車條件。測試時只有一個自駕控制器，disparity 依上面的 `start_controller:=false` 保持關閉。

## 7. 結束與後續合併

先停 MPPI，再停 pose adapter，最後停止 mapping 並等 bag 關閉。有隊友共用硬體時不要替他停止 sensors／teleop。

Janine 做好定位時，可直接不用這份 adapter；不要同時啟動兩套 `map → odom` 發布者。這份 branch 保留給你選擇，未合併 main。

要回 main，先停止使用本 branch 的節點，再切換並重建：

```bash
cd ~/car2_ws
git switch main
bash scripts/build_car.sh
```

要合併時，先實車測試，再在乾淨的更新副本執行：

```bash
git switch main
git pull --ff-only
git merge --no-ff origin/feature/slam-localization
git push origin main
```

合併步驟不是此次測試的前提。

## 驗證範圍

本機 44 項測試通過（含既有融合／控制回歸與新 adapter 的資料過期、TF／frame、時間戳、重複資料、失聯測試），並通過 Python、shell 語法與 RViz YAML 解析檢查。新增節點尚未在 ROS 2 Jazzy、DDS 或實車上執行；現有 SLAM 測試經驗不代表新介面已完成實車驗證。

參考：[slam_toolbox 官方說明](https://github.com/SteveMacenski/slam_toolbox)、[ROS 2 Jazzy tf2](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Learning-About-Tf2-And-Time-Py.html)。
