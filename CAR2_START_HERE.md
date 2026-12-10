> 歷史流程參考：目前的最終操作步驟與驗證狀態以 [FINAL_RUNBOOK.md](FINAL_RUNBOOK.md) 為準。本文件保留舊版流程，可能包含舊分支、初始定位方式或測試狀態。

# Car 1 / Car 2：三個視窗

速度固定預設 0.50～0.60 m/s。這個 repo 名字雖然叫 car2，也可選 car1。

| 選項 | Domain | 送入 EKF 的輪速 vx |
|---|---:|---:|
| car1 | 51 | 保留原值；週一仍需確認前進時為正 |
| car2 | 52 | 反轉；已用 12/05 三圈 bag 比較改善建圖 |

不修改原廠 ~/f1tenth_ws、VESC 馬達校正或手把設定。車輛 IP 請看現場標籤，不沿用另一台車的 IP。每個新視窗先 SSH 到同一台車。硬體已在跑就跳過視窗 1/2，不重複開。

## 車上第一次安裝／更新

尚未 clone：

```bash
git clone https://github.com/ITingLee/f1tenth_car2_imu_fusion.git ~/car2_ws
```

已經 clone：

```bash
cd ~/car2_ws
git pull --ff-only
```

安裝必要套件、編譯（不做整機 upgrade）：

```bash
sudo apt update
sudo apt install -y ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server
bash ~/car2_ws/scripts/build_car.sh
```

## 週一使用 Car 1

先架高、輪子離地。

**視窗 1：光達**

```bash
bash ~/car2_ws/scripts/car.sh car1 sensors
```

**視窗 2：手把與底盤**

```bash
bash ~/car2_ws/scripts/car.sh car1 teleop
```

按 LB 輕推搖桿確認轉動、放開停。先別按 RB。

**視窗 3：融合＋建圖＋避障＋自動錄 bag**

車身保持水平靜止，再執行：

```bash
bash ~/car2_ws/scripts/car.sh car1 mapping
```

看到 Gyro calibration complete 不等於全部驗證完。另開短暫 SSH 視窗確認：

```bash
bash ~/car2_ws/scripts/car.sh car1 check
```

必須 publish_tf=False、/fusion/ready=true。這份 profile 沿用已觀察的 /sensors/imu/raw、deg/s、空 frame 的水平車身假設；它不是實測安裝旋轉。如果實車不同，不繼續跑。

在上述檢查視窗貼上環境設定，再做兩個方向確認：

```bash
export ROS_DOMAIN_ID=51
source /opt/ros/jazzy/setup.bash
source ~/f1tenth_ws/install/setup.bash
source ~/car2_ws/install/local_setup.bash
ros2 topic echo /fusion/wheel_odom --field twist.twist.linear.x
```

LB 讓輪子按車頭前進方向轉時，數字應為正，確認後 Ctrl+C。若負值，放開 LB、停視窗 3，改用：

```bash
bash ~/car2_ws/scripts/car.sh car1 mapping wheel_vx_sign:=-1.0
```

不要改馬達命令正負號。接著放開 LB，輪子停穩，貼上：

```bash
ros2 topic echo /fusion/imu --field angular_velocity.z
```

緩慢轉動車身，從上往下看逆時針時應為正；這裡指整台車的朝向，不是車尾移動方向。Ctrl+C 結束查看。

確認後架高測 RB：按住會轉、放開會停；前方 40 cm 紙板應停。上述環境只用來查看，檢查完可關閉這個短暫視窗。

落地前：放開 RB、停視窗 3、放平地面，再重跑視窗 3 靜止校準。先短直線、放開停、再試一彎；沒有問題才繞場。不要在架高與落地之間沿用舊地圖。

發生 Fusion lost data / ready=false 鎖定就先停，不繞過 watchdog；保持車靜止，查明來源後重啟視窗 3。20 Hz EKF 與 5 cm SLAM 是減輕負載的設定，尚未在 Car 1 實測。

## 存圖／收工

放開 RB 停車，**視窗 3 先不要關**。在臨時 SSH 視窗執行：

```bash
bash ~/car2_ws/scripts/car.sh car1 save
```

成功後會印出完整 track.yaml 路徑。然後視窗 3 Ctrl+C，等待 rosbag 完成寫檔，再停止硬體。

地圖在 ~/car2_ws/maps，bags 在 ~/car2_ws/bags。在自己 Mac 終端機（未 SSH）把 CAR_IP 換成實際 IP：

```bash
mkdir -p ~/Downloads/car1_results
scp -r orin@CAR_IP:~/car2_ws/maps orin@CAR_IP:~/car2_ws/bags ~/Downloads/car1_results/
```

確認抓回後才關機。關機前也要確認隊友沒在用同台車。

## 中心線：在 UTM 跑即可，不需要占用車子

```bash
sudo apt install -y python3-numpy python3-scipy python3-skimage python3-pil python3-yaml python3-matplotlib python3-networkx
python3 ~/car2_replay_ws/src/f1tenth_control/scripts/extract_centerline.py \
  /實際路徑/track.yaml \
  --output-dir ~/Downloads/centerline_fixed

xdg-open ~/Downloads/centerline_fixed
```

若確認零散單點不是現場障礙物，才加 `--remove-isolated-speckles`。此選項只移除四周八格皆已知可通行的單一 occupied pixel，另存清理地圖，不改原圖。5 cm 圖的一點為 5 cm，2 cm 圖的一點為 2 cm。

輸出 centerline_preview.png、centerline_waypoints.csv、centerline_report.json。CSV 格式為 x_m,y_m,yaw_deg 三欄，不含標頭、沒有速度欄；速度由控制器另外設定。預設逆時針，需要順時針時加 --direction cw。淨空檢查未包含完整車身形狀、轉彎半徑或定位誤差；尚未實車驗證循跡。

傳回jetson:scp -r /你電腦上的路徑/race_track orin@車子IP:~/car2_ws/

## Car 2

把上述每一個 car1 換成 car2，helper 會自動使用 Domain 52、輪速反轉。兩台車不能混用 Domain/IP。

## 在 UTM 重播今天的 bag

tools/replay 保留離線比較工具；只用在 UTM、指定這份已驗證 bag。靜止尾段的預估偏差只存在離線 adapter，沒有加入實車校準。

```bash
source /opt/ros/jazzy/setup.bash
source ~/car2_replay_ws/install/setup.bash
python3 ~/car2_replay_ws/tools/replay/run_replay.py ~/Downloads/car2_debug_20261205_183014 --flip-wheel-vx --rviz
```

Domain 152 + localhost 隔離；只輸出 /offline/drive，不能拿這個 adapter 在車上啟動。看到 PLAYBACK FINISHED 後停止警告為資料結束的預期現象。
