#!/bin/bash
# ================================================================
# DAS Workspace Setup Script
# Sources all sensor workspaces in the correct dependency order.
#
# Usage: source scripts/setup.bash
# ================================================================

DAS_ROOT="/docker_ws/ubuntu20_04/Multi-Sensor-DAS"

# Source base ROS
if [ -f /opt/ros/noetic/setup.bash ]; then
  source /opt/ros/noetic/setup.bash
else
  echo "ERROR: /opt/ros/noetic/setup.bash not found"
  return 1
fi

# Source each workspace in dependency order
# CATKIN_SETUP_UTIL_ARGS=--extend prevents each workspace from clearing the
# previous one — without it, only the last sourced workspace would remain.
for ws in IMU_ws Gemini335L leishen_ws NLinkROS das_ws; do
  setup_file="${DAS_ROOT}/${ws}/devel/setup.bash"
  if [ -f "${setup_file}" ]; then
    CATKIN_SETUP_UTIL_ARGS=--extend source "${setup_file}"
    echo "[OK] Sourced ${ws}/devel/setup.bash"
  else
    echo "[WARN] ${setup_file} not found — ${ws} may not be built yet"
  fi
done

# Verify key packages are findable
echo ""
echo "--- Checking packages ---"
for pkg in imu_com lslidar_cx_driver orbbec_camera nlink_parser das_gui; do
  path=$(rospack find ${pkg} 2>/dev/null)
  if [ $? -eq 0 ]; then
    echo "  [OK] ${pkg} -> ${path}"
  else
    echo "  [WARN] ${pkg} not found"
  fi
done

echo ""
echo "DAS environment ready."
echo "  Launch full system:  roslaunch das_gui das_system.launch"
echo "  Launch GUI only:     roslaunch das_gui das_gui.launch"
echo "  Run GUI directly:    rosrun das_gui das_gui_node"

# 启动 ROS Bag 数据合并工具，可选择多个 Bag 文件、自定义保留话题及输出压缩格式
echo "  ROS Bag merge tool:  roslaunch das_gui bag_merge.launch"
