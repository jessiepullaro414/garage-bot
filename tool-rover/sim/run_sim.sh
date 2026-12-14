#!/bin/bash
# Start the tool rover sim with windows (Gazebo + RViz via WSLg) and SLAM. Extra args go to the launch file.
#   wsl -d ros2-jazzy -- bash /mnt/c/Users/root/Project/garage-bot/tool-rover/sim/run_sim.sh
#   wsl -d ros2-jazzy -- bash /mnt/c/Users/root/Project/garage-bot/tool-rover/sim/run_sim.sh cameras:=false
source /opt/ros/jazzy/setup.bash
source ~/gb_ws/install/setup.bash
exec ros2 launch garage_buddy_sim sim.launch.py slam:=true "$@"
