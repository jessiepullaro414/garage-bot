#!/bin/bash
# Build the tool rover ROS 2 workspace inside the ros2-jazzy WSL distro.
# The source stays here on C: (Project/garage-bot/tool-rover/ros2/src); build and install go to ~/gb_ws on ext4.
#   wsl -d ros2-jazzy -- bash /mnt/c/Users/root/Project/garage-bot/tool-rover/ros2/build.sh
set -eo pipefail
SRC="$(cd "$(dirname "$0")" && pwd)/src"
WS="$HOME/gb_ws"
mkdir -p "$WS/src"
for p in "$SRC"/*/; do
  ln -sfn "${p%/}" "$WS/src/$(basename "$p")"
done
source /opt/ros/jazzy/setup.bash
cd "$WS"
colcon build --symlink-install --event-handlers console_direct-
grep -q 'gb_ws/install/setup.bash' ~/.bashrc || echo 'source ~/gb_ws/install/setup.bash' >> ~/.bashrc
echo "built: source ~/gb_ws/install/setup.bash"
