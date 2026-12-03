#!/usr/bin/env bash
set -e

OUT_DIR="${HOME}/f1tenth_ws/track_mapping_slam_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${OUT_DIR}"
cd "${OUT_DIR}"

echo ">>> [1/2] 呼叫 slam_toolbox 進行 Pose-Graph 全局閉環序列化..."
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '${OUT_DIR}/pose_graph'}"
sleep 2

echo ">>> [2/2] 儲存 0.02 m/px 高解析度賽道地圖至 ${OUT_DIR}..."
ros2 run nav2_map_server map_saver_cli -f real_track_map

echo ">>> 完成！地圖已儲存於: ${OUT_DIR}/real_track_map.yaml"