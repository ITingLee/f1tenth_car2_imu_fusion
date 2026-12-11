> 歷史流程參考：目前的最終操作步驟與驗證狀態以 [FINAL_RUNBOOK.md](FINAL_RUNBOOK.md) 為準。本文件保留舊版流程，可能包含舊分支、初始定位方式或測試狀態。

# Car 1：手動建圖、三欄中心線、交給 MPPI

Mac 只用來更新 GitHub。以下車輛操作、下載、提取、回傳都在 UTM 終端機做。程式更新後，重新提取 CSV，避免沿用舊四欄檔案。

## 1. 車上更新（UTM 先 SSH 到 Car 1）

車輛 IP 使用現場標籤。首次安裝請參考 CAR2_START_HERE.md；已安裝的車執行：

```bash
cd ~/car2_ws &&
git pull --ff-only &&
bash scripts/build_car.sh
```

若 Git 報本機檔案有修改，先停下保留修改，不要使用 reset --hard。

## 2. 三個 SSH 視窗（全部連同一台 Car 1）

硬體已開就跳過相應視窗，避免重複啟動。首次確認時先架高、輪子離地。

視窗 1：

```bash
bash ~/car2_ws/scripts/car.sh car1 sensors
```

視窗 2：

```bash
bash ~/car2_ws/scripts/car.sh car1 teleop
```

視窗 3：保持車身水平靜止，啟動手動建圖。這裡明確關掉 disparity，Car 1 使用已確認的輪速反號。

```bash
bash ~/car2_ws/scripts/car.sh car1 mapping \
  start_controller:=false \
  wheel_vx_sign:=-1.0
```

## 3. 確認融合與方向

暫時另開一個 SSH 視窗：

```bash
bash ~/car2_ws/scripts/car.sh car1 check
```

`publish_tf` 應為 `False`，`/fusion/ready` 應為 `true`。前者是關閉原廠輪速節點的 TF，並非融合失敗。

第一次確認方向時，在這個視窗執行：

```bash
export ROS_DOMAIN_ID=51
source /opt/ros/jazzy/setup.bash
source ~/f1tenth_ws/install/setup.bash
source ~/car2_ws/install/local_setup.bash
ros2 topic echo /fusion/wheel_odom --field twist.twist.linear.x
```

按住 LB 輕推搖桿，輪子按車頭前進方向轉時，vx 應為正。放開 LB，Ctrl+C 結束查看。接著：

```bash
ros2 topic echo /fusion/imu --field angular_velocity.z
```

整台車從上方看緩慢逆時針旋轉，z 應為正。Ctrl+C 結束查看。`wheel_vx_sign` 只修輪速，不是 IMU 反號。

架高確認完：放開 LB、停止視窗 3、把車放平地面、保持靜止，再用相同指令重開視窗 3，重新校準及建圖。

## 4. 手動繞場

用 LB 輕推搖桿，先短直線、放開停，再試一彎，確認方向與地圖正常後繞場。不要按 RB。中心線移除速度欄不會改變手把油門；輕推即可。

若 `/fusion/ready` 變成 false 或出現資料遺失，先停車查原因；不要繞過 watchdog。這次不使用「閉環後自動收工」，SLAM 本身的閉環修正仍保留。中心線閉合也不等於 SLAM 已確認閉環。

## 5. 存圖與停止錄製

停車、放開 LB，視窗 3 保持開著。在臨時 SSH 視窗執行：

```bash
bash ~/car2_ws/scripts/car.sh car1 save
```

確認成功印出 `track.yaml` 路徑後，視窗 3 才 Ctrl+C，等待 rosbag 寫完。若隊友沒有使用硬體，才停止視窗 1、2。

## 6. 只抓最新地圖與 bag（UTM 本機，未 SSH）

第一行把車輛 IP 換成現場標籤的值。檢查印出的兩個資料夾時間是否為剛才那次。

```bash
car_ip=192.168.XX.XX
latest_map=$(ssh "orin@$car_ip" 'ls -1d ~/car2_ws/maps/car1_* 2>/dev/null | sort | tail -n 1')
latest_bag=$(ssh "orin@$car_ip" 'ls -1d ~/car2_ws/bags/car1_* 2>/dev/null | sort | tail -n 1')
printf 'Map: %s\nBag: %s\n' "$latest_map" "$latest_bag"
```

確認路徑有值、時間正確，再貼以下。此處使用每次獨立的資料夾，保留之前的結果。

```bash
if [ -n "$latest_map" ] && [ -n "$latest_bag" ]; then
  result_dir="$HOME/Downloads/car1_results/$(basename "$latest_map")"
  mkdir -p "$result_dir/map" "$result_dir/bags"
  scp "orin@$car_ip:$latest_map/track.yaml" \
      "orin@$car_ip:$latest_map/track.pgm" "$result_dir/map/" &&
  scp -r "orin@$car_ip:$latest_bag" "$result_dir/bags/"
else
  echo '找不到地圖或 bag，先不要繼續。'
fi
```

以下步驟沿用同一個 UTM 本機視窗的 `result_dir` 與 `car_ip`。

## 7. 在 UTM 提取中心線

更新 UTM 的程式副本：

```bash
cd ~/car2_replay_ws && git pull --ff-only
```

只需安裝一次：

```bash
sudo apt install -y python3-numpy python3-scipy python3-skimage python3-pil python3-yaml python3-matplotlib python3-networkx
```

提取並查看：

```bash
python3 ~/car2_replay_ws/src/f1tenth_control/scripts/extract_centerline.py \
  "$result_dir/map/track.yaml" \
  --output-dir "$result_dir/centerline" &&
xdg-open "$result_dir/centerline/centerline_preview.png"
```

預設保留所有障礙物，不加移除雜點選項。確認線完整位於可通行區域、未切牆，並查看報告：

```bash
cat "$result_dir/centerline/centerline_report.json"
head -n 3 "$result_dir/centerline/centerline_waypoints.csv"
```

報告 `clearance_check_passed` 應為 true。CSV 每列三欄，無標頭：`x_m,y_m,yaw_deg`；最後一列重複第一列。這項淨空檢查尚未驗證完整車身、轉彎半徑及定位誤差。

## 8. 整理同一份地圖與中心線，傳回 Jetson

```bash
mkdir -p "$result_dir/race_track"
cp "$result_dir/map/track.yaml" "$result_dir/map/track.pgm" "$result_dir/race_track/"
cp "$result_dir/centerline/centerline_waypoints.csv" \
   "$result_dir/centerline/centerline_preview.png" \
   "$result_dir/centerline/centerline_report.json" "$result_dir/race_track/"
```

請先停止正在使用舊路徑的 MPPI，再回傳，避免執行中更換資料：

```bash
scp -r "$result_dir/race_track" "orin@$car_ip:~/car2_ws/" &&
ssh "orin@$car_ip" 'ls -lh ~/car2_ws/race_track/'
```

交給 Everett 的車上路徑：

- CSV：`~/car2_ws/race_track/centerline_waypoints.csv`
- 地圖：`~/car2_ws/race_track/track.yaml`，同目錄有 `track.pgm`
- 三欄無標頭：x、y 是 map 座標（公尺），yaw 是度；沒有速度欄，速度由 MPPI 設定。

這裡完成資料交接，不會自動啟動 MPPI。開始循跡前，要確認 Everett 的 loader 接受三欄，且定位輸出與 CSV 都在同一份地圖的 map 座標中。AMCL 不是唯一選項，但重新啟動後僅有輪速／IMU odom 不足以定位到存下的地圖。MPPI 的啟動指令需依他的 branch 設定。
