#!/bin/bash
# ============================================================
#  run_ros.sh — ROS + RViz + error log (1 terminal)
#  Penggunaan: bash run_ros.sh
# ============================================================

WORKSPACE="$(cd "$(dirname "$0")" && pwd)"
LOG="/tmp/ros_sim.log"

source "$WORKSPACE/devel/setup.bash"
export ROS_PACKAGE_PATH="$WORKSPACE/src:$ROS_PACKAGE_PATH"

echo "[ROS] Simulasi USV — log disimpan ke $LOG"
echo "────────────────────────────────────────"

# roslaunch sudah include roscore otomatis.
# Semua output node (path_planning, rviz_visualizer, dll) tampil di sini.
# ERROR → merah, WARN → kuning lewat grep color.
roslaunch "$WORKSPACE/src/lss_autonomy/launch/lss_webui_sim.launch" 2>&1 | tee "$LOG" | \
    grep --line-buffered -E --color=always \
        "ERROR|WARN|\[POS\]|\[GOAL\]|\[TIMEOUT\]|$"
