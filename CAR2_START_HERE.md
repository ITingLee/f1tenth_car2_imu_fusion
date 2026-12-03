# car2：IMU + 輪速 EKF 融合測試版

這是以你上傳的專案為基礎製作的更新包；不是已經在 car2 實測通過的版本。你已選擇明天到實驗室查 IMU topic，因此本版不猜名稱、不自動選第一個 IMU。

## 做了什麼

輪速 `/odom` 的車身前進速度 vx + 經安裝座標轉換、靜止零偏校正的 IMU yaw rate → robot_localization EKF → `/odometry/filtered` 與 `odom → base_link` TF → slam_toolbox。

LiDAR `/scan` 照常送 SLAM。這裡的 EKF 融合的是輪速與 IMU；LiDAR 由 SLAM 做 scan matching，並非把 LiDAR 原始資料直接輸入 EKF。

不使用輪速積分的 yaw/position 當獨立量測，避免和同源輪速重複融合。不使用尚未確認有效的 IMU quaternion 或加速度。這是正式 EKF 套件，不是前一版手寫 yaw 混合。

IMU 先以 TF 轉成 base_link 座標，再保持靜止至少 2 秒且至少 40 筆校正。輪速須低於 0.02 m/s、輪速 yaw rate 低於 0.03 rad/s，且 gyro 必須穩定；校正期間請確實放平不動，這些條件無法替代人工確認車輛靜止。gyro variance floor=0.0025 (rad/s)^2、wheel vx variance floor=0.04 (m/s)^2 是保守起始值，仍需用車上資料調整。

只讓 EKF 發布 odom → base_link。保留原有 teleop.launch.py 的 base_link → laser 靜態 TF，不啟動舊 odom_tf_bridge.py。

避障另外修正了「跨兩個空隙取中位數」和「前方很近仍轉彎前進」；預設 max_speed=0.30、min_speed=0.20 m/s、max_steering_angle=0.26 rad。這些是初測命令上限，實際可動速度、角度及煞停距離仍要在 car2 檢查。

## 1. 更新專案

解壓更新包。將補丁套用到 car2 實際 ROS 工作區（以下路徑僅作例子，請依實際位置修改）：

```bash
bash /path/to/car2_imu_fusion/APPLY_PATCH.sh ~/f1tenth_ws
```

此腳本只更新列出的 8 個融合、控制、測試與建置檔，先備份既有檔案；不更動 vesc.yaml、teleop、光達 IP 或硬體啟動設定。setup.py/package.xml 以本次上傳版本為基礎，若隊友後來有修改，先比對再套用。不要直接用整包覆蓋車上既有驅動工作區。

每個終端 source 車上**實際安裝版本**的 ROS，不要猜 jazzy/humble。確認：

```bash
printenv ROS_DISTRO
export ROS_DOMAIN_ID=52
```

52 來自你上傳的專案文件（car2），仍需和車上現有設定核對；筆電/車上同一網域。

若缺套件，車上 Ubuntu/ROS apt 環境可安裝：

```bash
sudo apt update
sudo apt install ros-${ROS_DISTRO}-robot-localization ros-${ROS_DISTRO}-slam-toolbox
```

接著在實際工作區：

```bash
cd ~/f1tenth_ws
colcon build --symlink-install --packages-select f1tenth_control
source install/setup.bash
ros2 pkg executables f1tenth_control
```

應看到 fusion_inputs 與 disparity_extender。每個新終端都要 source 相同 ROS 與 install/setup.bash。

## 2. 啟動既有硬體，查出 IMU

先架車或保持可靠手動接管，依 car2 原本的方式啟動硬體。若車上已啟動，**不要再開第二份 teleop / VESC / Hokuyo driver**。此更新包的融合 launch 不替你啟動硬體。

既有硬體尚未啟動且確定使用本專案時，可以分終端使用：

```bash
ros2 launch f1tenth_control teleop.launch.py
ros2 launch f1tenth_control sensors_launch.py start_cam:=false start_lidar:=true
```

這不會自動啟動 IMU；IMU 必須由原本 VESC/IMU 驅動提供。若最後確認使用相機 IMU，需要啟動該 IMU 串流及正確的相機安裝 TF，不能只靠把 start_cam 改為 true 就假定有效。

查詢：

```bash
ros2 topic list -t
```

找類型 `sensor_msgs/msg/Imu`。以下把 topic 路徑存在變數，**改成現場實際名稱**：

```bash
car2_imu_topic=/replace_with_actual_imu_topic
ros2 topic info "$car2_imu_topic" -v
ros2 topic echo "$car2_imu_topic" --once
ros2 topic echo /odom --once
ros2 topic hz "$car2_imu_topic"
```

hz 持續執行，檢查後 Ctrl+C。確認 IMU 來自 car2、angular_velocity 有資料、angular_velocity_covariance[0] 不是 -1、header 有合理時間戳和 frame_id。orientation_covariance[0]=-1 沒關係，本版只用 gyro。

`/odom` 的 child_frame_id 必須是 base_link，twist.linear.x 是以車身座標表示的速度。若不同，需依實際 frame 更改/轉換，不能只改字串。

檢查安裝 TF（將 actual_imu_frame 改成上一個訊息的 frame_id）：

```bash
ros2 run tf2_ros tf2_echo base_link actual_imu_frame
ros2 run tf2_ros tf2_echo base_link laser
```

若缺少 IMU 安裝 TF，融合節點會等待並警告。必須取得 IMU 真實相對車身的安裝旋轉；不要先填 identity 假裝對齊，也不要任意只改 gyro 符號。若 IMU 本來就使用 base_link frame，須確認驅動確實已完成轉換。

所有實體設備用一致時鐘，use_sim_time=false；stamp 過舊/超前/重複的量測會拒收。

## 3. 啟動融合與 SLAM，先不自動開車

停止舊 odom_tf_bridge.py、其他 EKF、自寫 online_slam.py、舊 slam_toolbox 以及其他自主控制器；保留硬體與遙控。不要啟動 pure_pursuit.launch.py，它會開另一個控制器及 teleop。

確認 vesc_to_odom_node 不發布動態 TF（本次檔案已是 false）：

```bash
ros2 param get /vesc_to_odom_node publish_tf
```

實際 node 有 namespace 時使用 `ros2 node list` 裡的名稱。若是 true，應使用 car2 硬體設定停用該 TF 並依需要重啟硬體；不要讓它與 EKF 同時發布 odom → base_link。

融合啟動（同一個終端先設好 car2_imu_topic）：

```bash
ros2 launch f1tenth_control car2_fusion_mapping.launch.py imu_topic:="$car2_imu_topic"
```

本命令預設不啟動自主控制。整台車放平、保持靜止，等至少 2 秒，看到 Gyro calibration complete。

另開終端檢查：

```bash
ros2 topic echo /fusion/ready
ros2 topic echo /fusion/imu --once
ros2 topic echo /odometry/filtered --once
ros2 run tf2_ros tf2_echo odom base_link
```

ready 應持續 true。靜止時 /fusion/imu 的 angular_velocity.z 應接近零；人工緩慢把車身往左轉時，應為正。確認實際左右旋轉對應正確，再進入低速行駛。

若 ready 一直 false：依序查 imu topic、odom child frame、安裝 TF、時戳、是否完成靜止校正、EKF 是否輸出。不要關閉 readiness 檢查讓車硬跑。

## 4. 再啟動自主控制

先架車確認遙控接管、方向正負與速度停止，再放地面低速短程測試：

```bash
ros2 run f1tenth_control disparity_extender
```

預設必須 fusion ready，而且 ready 心跳失聯 0.3 秒會停；LiDAR 超過 0.25 秒未更新或時間戳無效也會停。正前方 ±15° 內距離 <=0.55 m 會停，不會再強制轉彎前進。這仍不是全車身碰撞檢查，側面與轉彎掃掠必須現場驗證。

若低速命令不動，先確認車上驅動與 mux，不要直接拉到競速速度。可調參數已暴露，例如：

```bash
ros2 run f1tenth_control disparity_extender --ros-args -p max_speed:=0.35 -p min_speed:=0.25
```

任何時候，只有一個自主控制器發布 /drive；手動遙控經原本較高優先權 mux 接管。檢查 `/drive`、`/ackermann_drive` 的 publisher/subscriber 確認指令路徑。

## 5. 中斷、恢復與儲存

融合曾 ready 後，如果 IMU、輪速或 EKF 輸出斷訊，ready 會鎖成 false，自主控制停車。這時不要直接重新放行：停止自主控制，停止融合/SLAM launch，再重新啟動、靜止校正，建立新的地圖測試。因中斷期間可能漏掉角速度，不能把中斷前後的軌跡當作連續可靠資料。

這裡沒有宣稱 EKF 會停止發布預測 TF；停車是控制器根據 readiness 執行。手動接管仍可依現場 mux 設定操作。

建議另外錄包，將實際 IMU topic 帶入：

```bash
ros2 bag record -o car2_imu_trial /scan /odom "$car2_imu_topic" /fusion/imu /fusion/ready /odometry/filtered /tf /tf_static /drive
```

地圖穩定、確認閉環後再存圖。serialize_map 只是存 pose graph，不會強制閉環。此融合減少使用輪速推算 yaw 的依賴，但 gyro 仍可能漂移、輪速仍可能因打滑不準，不能保證地圖自動閉合。

## 6. 驗證與檔案

已通過 14 項針對性回歸測試，使用原始 callback/math 的 AST 載入與 message doubles，涵蓋 IMU 安裝旋轉、校正時長、移動/斷流/噪音校正拒絕、timestamp 拒收、分離空隙目標、前方停止、scan watchdog、融合 readiness 與失效鎖定。

Python 語法、package.xml、YAML、EKF 15 維選擇向量也已檢查。這個執行環境未安裝 ROS 2，因此未執行 colcon build、robot_localization 真正濾波、launch/DDS/TF 整合、rosbag 重播或 car2 實車。明天必須執行上述啟動與方向檢查。

新增/修改：fusion_inputs.py、disparity_extender.py、car2_ekf.yaml、f1_slam.yaml、car2_fusion_mapping.launch.py、setup.py、package.xml、test_car2_fusion.py。

舊 odom_tf_bridge.py 仍留在完整專案快照中供比對；新 launch 完全不使用它，請不要同時執行。

官方文件：
- https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/configuring_robot_localization.rst
- https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/state_estimation_nodes.rst
