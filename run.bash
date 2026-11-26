#!/bin/bash
# Starts everything the inspection needs, then runs main.py.
# Before running: the UR pendant must be in remote control with the
# External Control program playing, and the Panther driver must be up.

# Run from the project folder so models/ and controllers/ are found,
# wherever this script is started from.
cd "$(dirname "$0")"

# When main.py finishes (or you press Ctrl+C), shut down the UR driver
# and the LiDAR node too, instead of leaving them running in the background.
trap 'kill $(jobs -p) 2>/dev/null' EXIT

ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5e \
  robot_ip:=10.15.20.50 \
  launch_rviz:=false &

# Give the UR driver time to connect before starting the next thing.
sleep 3

ros2 run rplidar_ros rplidar_node &

sleep 2

python3 main.py
