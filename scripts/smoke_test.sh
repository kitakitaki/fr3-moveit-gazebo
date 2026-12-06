#!/usr/bin/env bash

set -euo pipefail

echo "[1/5] ROS 2 and colcon"
ros2 --help >/dev/null
colcon --help >/dev/null
echo "ROS_DISTRO=${ROS_DISTRO:-unknown}"

echo "[2/5] Required ROS packages"
for package in \
  moveit_ros_move_group \
  ros_gz_sim \
  gz_ros2_control \
  controller_manager \
  franka_description \
  franka_fr3_moveit_config \
  franka_gazebo_bringup
do
  printf '%-28s %s\n' "$package" "$(ros2 pkg prefix "$package")"
done

echo "[3/5] ROS publish/subscribe"
ros2 run demo_nodes_cpp talker >/tmp/robotics_talker.log 2>&1 &
talker_pid=$!
trap 'kill "$talker_pid" 2>/dev/null || true' EXIT
sleep 2
timeout 12 ros2 topic echo \
  /chatter std_msgs/msg/String \
  --once --no-daemon --spin-time 3 \
  >/tmp/robotics_chatter.txt
kill "$talker_pid" 2>/dev/null || true
wait "$talker_pid" 2>/dev/null || true
trap - EXIT
sed -n 's/^data: /received: /p' /tmp/robotics_chatter.txt | head -1

echo "[4/5] Gazebo physics server"
gz sim -s -r -v 2 --iterations 10 empty.sdf \
  >/tmp/robotics_gazebo_server.log 2>&1
gz sim --versions | sed -n '1p'

echo "[5/5] Python analysis libraries"
python3 -c 'import numpy, sympy, matplotlib; print("numpy/sympy/matplotlib: OK")'

echo "Stage 1 smoke test: PASS"
