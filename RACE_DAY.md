# Car 1：先 disparity，搬車後重新定位，MPPI／遙控備案

Branch：`feature/slam-race-ready`。這份文件取代舊版「SLAM 全程不能關」的現場流程。原本 mapping／EKF 設定保留；新增保存 pose graph、載入定位、disparity 牆距修正。**不修改或代為啟動 Everett 的 MPPI。**

## 先理解這次的變更

1. 建圖仍用原本測過的 SLAM。disparity 獨立開在另一個視窗，失敗時可以只停控制器，不必連 SLAM 一起停掉。
2. 停車後用 `save-session` 同時保存 `track.yaml`、`track.pgm`、`track.posegraph`、`track.data`。單存 YAML／PGM 不足以讓 slam_toolbox 重新載入定位。
3. 保存成功後可以停止 mapping、把車拿走等待。放回賽道後重新啟動融合與 SLAM **localization 模式**，讀回同一份 pose graph。
4. 這時需要 RViz2 **2D Pose Estimate**，告訴 slam_toolbox 放回後的位置及朝向，再觀察 scan 與牆壁是否對齊。這不是 AMCL。
5. 選擇手動切換：先 disparity，不行就停掉，讓 Everett 開 MPPI；再不行就停掉 MPPI，改 LB 遙控。不能兩個控制器一起發布 `/drive`。

**拿起車會破壞輪速／IMU 的地面運動假設，不能靠保留舊 odom 確保位置正確。每次搬車都先停控制器，放回後重開融合／定位並重新設初始位置。**

## A. Mac 更新專用 branch

下載本次 `car1_race_update.zip` 到 Downloads。不要再執行舊的 `slam_localization_mac_update.zip` 更新腳本。

```bash
cd ~/Downloads &&
unzip -o car1_race_update.zip &&
bash ~/Downloads/car1_race_update/apply_mac.sh
```

腳本使用專用副本 `~/Downloads/car1_race_branch_update`，只建立／推送 `feature/slam-race-ready`，不合併 main，也不碰其他 repo 副本。需沿用 Mac 上已有的 GitHub push 登入與 Git 作者設定。若有修改或 patch 衝突會停止，不使用強制覆蓋。

## B. 車上更新與 build

UTM SSH 到 Car 1。第一次更新前先停止舊控制器、mapping／localization；隊友共用硬體時協調後再操作。

```bash
cd ~/car2_ws
git status --short
```

有修改先保留處理；工作目錄乾淨後：

```bash
git fetch origin
git switch feature/slam-race-ready
git pull --ff-only
bash scripts/build_car.sh
```

本次沿用原有 ROS 2 Jazzy、slam_toolbox、robot_localization、nav2_map_server，不新增 AMCL。缺套件時依 `build_car.sh` 印出的指令安裝。若 `python3-yaml` 不存在，再安裝 `sudo apt install -y python3-yaml`。

Car 1 全程 domain 51，Car 2 是 52。以下以目前已確認的 Car 1 輪速反號 `wheel_vx_sign:=-1.0` 示範。不要因為調整路徑，就任意更改 IMU 正負號或馬達正負號。

## C. 第一次進場：disparity 跑、SLAM 同時建圖

每個指令在獨立 SSH 視窗執行；硬體已開就跳過，不重複啟動。

視窗 1，LiDAR：

```bash
bash ~/car2_ws/scripts/car.sh car1 sensors
```

視窗 2，teleop／VESC／mux：

```bash
bash ~/car2_ws/scripts/car.sh car1 teleop
```

視窗 3，原本的融合與 mapping，車子放平、保持靜止等校準：

```bash
bash ~/car2_ws/scripts/car.sh car1 mapping \
  start_controller:=false \
  wheel_vx_sign:=-1.0
```

**這條指令保持不變。**`start_controller:=false` 是為了讓 disparity 在視窗 4 獨立啟停，而不是不能用 disparity。

另開臨時視窗先確認融合：

```bash
bash ~/car2_ws/scripts/car.sh car1 check
```

視窗 4，啟動修改後的 disparity：

```bash
bash ~/car2_ws/scripts/car.sh car1 disparity
```

此命令以 **0.30–0.45 m/s** 作為第一次測試速度，保留原本前方／scan／fusion watchdog。也保留原本 steering gain 與最大轉向角，不直接把所有左轉都削小。

| 牆距修正參數 | 起始值 | 意義 |
| --- | --- | --- |
| `side_target_clearance` | 0.45 m | LiDAR 中心到側牆的期望最小側向距離；不是保證會維持到這個值 |
| `side_stop_distance` | 0.22 m | 側向估計過近時停車；車寬假設為原本的 0.35 m |
| `side_steering_gain` | 0.65 rad/m | 靠左時往右修，靠右時往左修 |
| `side_max_correction` | 0.08 rad | 每次修正量上限，約 4.6° |

側牆估計取左右 55°–85° 的有效回波，換算側向距離；至少三個回波才使用，以第 20 百分位降低單點雜訊影響。修正作用時使用最低測試速度。這不是完整車身碰撞檢查，側面障礙及彎道仍要現場確認。

目前 repo 的搖桿設定：**LB=手動；RB=讓自駕指令經 mux 通過；兩個都放開時 default teleop 發零速。**實車若載入其他工作區設定，行為可能不同。首次先架高驗證實際輸出與按鍵，不只看 `/drive`，也看 mux 後的 `/ackermann_cmd`。放開 RB 應停車；按 LB、搖桿置中也應停車。

落地後按住 RB，低速先試一小段與一個左彎；不要同時按 LB 和 RB。若還是擦牆、方向相反或出現異常跳動，立即放開 RB，停 controller，不持續硬跑。可先用 LB 手動繞場把地圖補完。

只有確認修正方向正確、仍覺得稍靠左，才小幅把目標牆距調到 0.50 m（先停掉原 disparity 再開）：

```bash
bash ~/car2_ws/scripts/car.sh car1 disparity \
  -p min_speed:=0.55 \
  -p max_speed:=0.60
```

目前沒有實車 bag 可以證明 0.45／0.50 m 哪個最合適；不宣稱一定不擦邊。

## D. 停車、存圖與 pose graph，再搬車等待

1. 放開 RB，搖桿置中。視窗 4 Ctrl+C 停 disparity；若由 Everett 控制，他也須先停 MPPI。
2. 必要時另開 SSH 發送零指令。這不會蓋過仍在發命令的其他 controller，所以必須先停 controller：

```bash
bash ~/car2_ws/scripts/car.sh car1 stop
```

3. 車保持在地面、完全靜止，視窗 3 的 mapping **這時還不能關**。待地圖穩定後執行：

```bash
bash ~/car2_ws/scripts/car.sh car1 save-session
```

程式會暫停 SLAM 接收新測量，等待既有地圖發布週期，保存 pose graph 與 raster map，檢查四個檔案並寫 `session.json` 雜湊，再恢復先前的 mapping 狀態。若任何一步失敗，不把它當作完整可重定位存檔；看清錯誤再處理。

成功會印出：

```text
Session saved: /home/orin/car2_ws/maps/car1_session_時間
Localization graph: /home/orin/car2_ws/maps/car1_session_時間/track
```

4. 確認成功後，視窗 3 Ctrl+C，等 rosbag 關閉完成。若另開過 `slam_pose` 也停掉。
5. **現在才把車拿起來移開等待。**不要讓自駕控制器在搬車時繼續執行。

原本的 `car.sh car1 save` 仍只存 YAML／PGM；這次要使用 **`save-session`**，才能保存重新定位所需資料。

## E. 等待時，在 UTM 提取並回傳中心線

以下是 UTM 本機視窗，**未 SSH**。車輛 IP 填現場標籤；先確認印出的 session 是剛才那份：

```bash
car_ip=192.168.XX.XX
latest_map=$(ssh "orin@$car_ip" 'ls -1d ~/car2_ws/maps/car1_session_* 2>/dev/null | sort | tail -n 1')
printf 'Session: %s\n' "$latest_map"
```

`latest_map` 不能是空值。下載同一份存檔，不混用先前地圖：

```bash
if [ -n "$latest_map" ]; then
  result_dir="$HOME/Downloads/car1_results/$(basename "$latest_map")"
  mkdir -p "$result_dir/map"
  scp "orin@$car_ip:$latest_map/track.yaml" \
      "orin@$car_ip:$latest_map/track.pgm" \
      "orin@$car_ip:$latest_map/track.posegraph" \
      "orin@$car_ip:$latest_map/track.data" \
      "orin@$car_ip:$latest_map/session.json" "$result_dir/map/"
else
  echo '沒有完整 session，先不要繼續。'
fi
```

更新 UTM 的工具副本，先確認沒有未提交修改，再切 branch：

```bash
cd ~/car2_replay_ws
git status --short
git fetch origin
git switch feature/slam-race-ready
git pull --ff-only
```

首次缺提取套件時安裝：

```bash
sudo apt install -y python3-numpy python3-scipy python3-skimage \
  python3-pil python3-yaml python3-matplotlib python3-networkx
```

沿用同一個視窗的 `result_dir`：

```bash
python3 ~/car2_replay_ws/src/f1tenth_control/scripts/extract_centerline.py \
  "$result_dir/map/track.yaml" --output-dir "$result_dir/centerline"
xdg-open "$result_dir/centerline/centerline_preview.png"
cat "$result_dir/centerline/centerline_report.json"
```

檢查路線完整位於可通行區域，`clearance_check_passed=true`。CSV 仍是無標頭三欄 `x_m,y_m,yaw_deg`；5 cm 目標取樣再平滑，不改既有演算法。這個檢查不包含完整車身／轉彎半徑。

整理並回傳，MPPI 此時必須未啟動：

```bash
mkdir -p "$result_dir/race_track"
cp "$result_dir/map/track.yaml" "$result_dir/map/track.pgm" \
   "$result_dir/map/track.posegraph" "$result_dir/map/track.data" \
   "$result_dir/map/session.json" "$result_dir/race_track/"
cp "$result_dir/centerline/centerline_waypoints.csv" \
   "$result_dir/centerline/centerline_preview.png" \
   "$result_dir/centerline/centerline_report.json" "$result_dir/race_track/"
scp -r "$result_dir/race_track" "orin@$car_ip:~/car2_ws/"
```

## F. 放回賽道，重新啟動 SLAM 定位

車放平、輪子朝向已知位置、保持靜止。LiDAR 與 teleop 硬體視窗若仍開著，不重開。確認原 mapping／融合／pose adapter 都已停止。

SSH 視窗 3：

```bash
bash ~/car2_ws/scripts/car.sh car1 localization \
  graph:=$HOME/car2_ws/race_track/track \
  wheel_vx_sign:=-1.0
```

這會啟動原本的 IMU 校準／EKF、slam_toolbox 官方 localization launch，以及定位輸出。**不啟動 disparity 或 MPPI。**`graph` 是檔名前綴，不是 `track.yaml`；程式會檢查 `.posegraph` 與 `.data` 都存在且不為空。

啟動預設的 `[0,0,0]` 只是讓 graph 載入的暫時猜測，**不能當作車的實際位置**。若已知大概座標，可額外傳 `initial_x:=... initial_y:=... initial_yaw:=...`（yaw 是 radians）；仍需下列 RViz 確認。

UTM 本機：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
rviz2 -d ~/car2_replay_ws/src/f1tenth_control/rviz/slam_localization.rviz
```

UTM 與車要在可互通的 DDS 網路，時鐘也要同步。`ROS_DOMAIN_ID=51` 必須一致；只有 SSH 通不代表 DDS 一定通。RViz 無 map 時，先用 `ros2 topic list` 檢查。

1. 等融合校準完成。
2. 點 **2D Pose Estimate**，在已保存地圖上車子現在的位置按住，往實際車頭方向拖曳放開。
3. 等 SLAM 處理新掃描；必要時只用 LB 做短距離、低速手動移動。不要求 Ackermann 車原地旋轉。
4. 觀察 scan 貼合牆壁、位置方向合理，短距離移動後仍保持對齊。必要時重新指定初始位置。

定位輸出預設等待初始位置輸入與後續 SLAM pose／TF 更新，才可能將 `/localization/ready` 設為 true；這只是資料條件，不代表誤差一定小，仍需上述視覺確認。

若定位始終不對，不開始 MPPI。disparity 與遙控不依賴 map pose：可以先停視窗 3 的 localization，改用 `bash ~/car2_ws/scripts/car.sh car1 fusion wheel_vx_sign:=-1.0` 只維持融合，再試 disparity；也可直接 LB 手動。

## G. 回場後依序 disparity → Everett MPPI → 手動

### 先試 disparity

視窗 3 保留定位，視窗 4：

```bash
bash ~/car2_ws/scripts/car.sh car1 disparity
```

架高與低速確認後，依實際 mux 設定按住 RB。定位尚未完成不會阻止 disparity，因為它只需要 LiDAR 和融合健康，不讀 CSV。

### disparity 不行，換 Everett 的 MPPI

1. 放開 RB，車停好，視窗 4 Ctrl+C 停 disparity。
2. 執行 `bash ~/car2_ws/scripts/car.sh car1 stop` 發零指令。
3. 視窗 3 的 localization 保留，確認重新定位正確。
4. Everett 從他的電腦開自己的 MPPI，使用相同 domain、可互通的 DDS 與同步時鐘，確保只有他的 controller 發 `/drive`。這份更新**不包含他的 MPPI 命令或演算法改動**。

給 Everett 的資料：

| 介面／檔案 | 說明 |
| --- | --- |
| 車上 `~/car2_ws/race_track/centerline_waypoints.csv` | 他若在自己電腦讀檔，必須把同一份 CSV 複製到他電腦，不能直接用車上的路徑 |
| `/localization/pose` | `geometry_msgs/msg/PoseStamped`，frame=`map`，位置 m、方向 quaternion，保留 TF 時間戳 |
| `map → base_link` TF | 也可直接讀取車身在保存地圖中的 pose |
| `/localization/ready` | Bool 資料健康旗標；不是精度保證。需監控訊息是否持續收到 |
| `/odometry/filtered` | odom frame 的 EKF；body twist 可用，pose 不可直接拿來比對 map CSV |
| `/scan` | `sensor_msgs/msg/LaserScan`，建議 Best Effort 訂閱 |
| `/drive` | 他的 `ackermann_msgs/msg/AckermannDriveStamped` 輸出，需與現場 mux 接法一致 |

收到 pose 後必須讀 frame 與時間戳，將 quaternion 轉 yaw；CSV 的 yaw 是 degrees。MPPI 必須有定位／scan／heartbeat 過期停車與退出送零指令。若他尚未完成這些介面，先不要假設目前 repo 的舊 controller 能直接用新 CSV 循跡。

檢查車上定位，另開 SSH 視窗：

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

有需要看持續更新的 TF：

```bash
ros2 run tf2_ros tf2_echo map base_link
```

### MPPI 也不行，改遙控

放開 RB；Everett 必須在他的電腦停 MPPI，並確認 `/drive` 不再持續發布非零命令。車上可再跑一次 `car1 stop`。按住 LB 用搖桿手動控制；自駕 controller 都關掉，避免切換時恢復舊命令。遙控不需要 SLAM 定位才能行駛。

## H. 結束與回 main

先停止控制器，接著停止定位／融合；若有錄 bag 等它關閉。隊友共用硬體時不要直接替他停 sensors／teleop。

branch 尚未 merge main。要切回 main，先停止本 branch 節點，工作目錄乾淨後：

```bash
cd ~/car2_ws
git switch main
bash scripts/build_car.sh
```

## 驗證範圍

本機 57 項測試通過：既有融合／控制回歸、新增牆距修正方向／對稱性／停車、graph 檔案檢查、localization 設定、初始 pose gating、保存成功／失敗恢復狀態。另做 Python、shell 語法及 RViz YAML 解析檢查。

開發環境沒有 ROS 2，**新增 saved-graph localization、pose adapter 與牆距修正尚未完成 Jazzy／DDS／實車測試**。原本 mapping 測過，不等於以上新增部分已測過。參數是低速現場測試的起點，不能保證一定轉得過所有彎或完全不擦邊。

API 已對照 [slam_toolbox Jazzy 原始碼](https://github.com/SteveMacenski/slam_toolbox/tree/jazzy)：`SerializePoseGraph`、`Pause`、官方 `localization_launch.py` 與 localization 的 `/initialpose` 介面。儲存 graph 是額外功能；只存 raster map 無法取代它。
