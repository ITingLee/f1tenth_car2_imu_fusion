> 歷史流程參考：目前的最終操作步驟與驗證狀態以 [FINAL_RUNBOOK.md](FINAL_RUNBOOK.md) 為準。本文件保留舊版流程，可能包含舊分支、初始定位方式或測試狀態。

# Everett MPPI 接線修正版

Branch：`feature/slam-race-ready`。已合併 Everett 在 main 的 `c766a65`（added waypoint tracking），保留他的 MPPI 演算法、速度／轉向限制及原本 `/scan` Reliable QoS。

## 修改內容

- `mode:=waypoint` 只使用 `/localization/pose`（PoseStamped，map frame），不再用輪速 `/odom` 對照 map CSV。
- `mode:=reactive` 保留 `/odom`，不需要 `/localization/ready`；仍需要車上的融合健康輸出。
- 兩種模式都等待有效 scan、狀態與 `/fusion/ready`，waypoint 另等 `/localization/ready`。
- scan／狀態逾 0.3 秒、ready heartbeat 逾 0.5 秒，或輸出 NaN／超過既有 optimizer 限制，送零速。回傳控制結果前再次檢查資料，避免計算期間過期仍發布。
- RViz 的 `/initialpose` 只要求 waypoint controller 停車等候 SLAM 新定位，不直接把手動猜測當作追蹤位置，也不再存取不存在的 `.point` 欄位。reactive 不用 map 初始猜測覆寫 odom。
- 計算例外與一般程式退出清理時先送零指令；無法涵蓋 SIGKILL、電腦斷電或完全卡死，車端仍需手把／實際 mux 的停車機制。
- 紀錄預設存在執行電腦的 `~/mppi_logs/時間/`，不要求 `/home/orin`。可用 `log_directory` 參數指定；`show_plots` 預設 false。

## 推送後：車與 Everett 電腦都更新 branch

先停止正在執行的程式，保留未提交修改。各自在自己的 repo 執行：

```bash
git fetch origin
git switch feature/slam-race-ready
git pull --ff-only
```

車上仍使用 `bash ~/car2_ws/scripts/build_car.sh` 建置定位套件。Everett 電腦在同一份 repo 根目錄，載入 ROS 2 Jazzy 與他原本提供 ackermann_msgs 等訊息的環境後：

```bash
colcon build --symlink-install --packages-select controller
source install/local_setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
```

PyTorch／CUDA 沿用 Everett 原本可運行的環境，不另外換版本。兩台電腦需 DDS 互通且時鐘同步，時間戳超過上述時效會停車。

## 建圖時的 reactive MPPI

先停 disparity；車上 mapping 與融合持續執行，再由 Everett 電腦啟動：

```bash
ros2 run controller hardware_controller --ros-args -p mode:=reactive
```

## 回場後的 waypoint MPPI

依 RACE_DAY.md 在車上載入保存的 graph，RViz 指定初始位置，確認定位對齊。把同一份 CSV 複製到 Everett 電腦。以下 `/absolute/path/to/centerline_waypoints.csv` 必須換成他電腦的實際路徑：

```bash
ros2 run controller hardware_controller --ros-args \
  -p mode:=waypoint \
  -p waypoint_file:=/absolute/path/to/centerline_waypoints.csv
```

這份 CSV 是無標頭 x_m,y_m,yaw_deg。不要把車上的檔案路徑直接當作 Everett 電腦上的路徑。

MPPI 的速度上限與轉向限制沒有改成 disparity 的 0.55–0.60 m/s；數值保留 Everett 的原設定。程式只在健康資料到齊後發布非零指令；能否實際驅動仍由車上的 mux／手把設定決定。切換控制器時先停上一個，不能兩個程式一起發 `/drive`。

## 驗證

78 項本機測試通過：既有 f1tenth_control 回歸與新增 ROS-independent controller callback 測試。新增測試覆蓋缺資料、過期、錯 frame、重設初始位置、無效輸出與計算例外停車。

此環境沒有 ROS 2／PyTorch，未執行 Everett 的 waypoint 數值測試、CUDA、DDS 或實車測試。測試中的 optimizer 是替代物，不能將 callback 測試當作 MPPI 循跡性能驗證。
