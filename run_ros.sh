#!/bin/bash
# ============================================================
#  run_ros.sh — ROS + RViz + error log (1 terminal)
#  Penggunaan: bash run_ros.sh
# ============================================================

WORKSPACE="$(cd "$(dirname "$0")" && pwd)"
LOG="/tmp/ros_sim.log"

source "$WORKSPACE/devel/setup.bash"

echo "[ROS] Simulasi USV — log disimpan ke $LOG"
echo "────────────────────────────────────────"

# roslaunch sudah include roscore otomatis.
# Semua output node (path_planning, rviz_visualizer, dll) tampil di sini.
# ERROR → merah, WARN → kuning lewat grep color.
roslaunch lss_autonomy lss_webui_sim.launch 2>&1 | tee "$LOG" | \
    grep --line-buffered -E --color=always \
        "ERROR|WARN|\[POS\]|\[GOAL\]|\[TIMEOUT\]|$"
