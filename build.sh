#!/bin/bash
# Build the workspace. Run from anywhere:  ./build.sh
#
# Plain `colcon build` works on a stock Ubuntu 24.04 + ROS 2 Jazzy install.
# This wrapper additionally pins the system interpreter, because a conda or
# pyenv python earlier on PATH makes ament's package_xml_2_cmake step fail
# with "No module named 'catkin_pkg'" -- the conda interpreter does not have
# the ROS python packages.

set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS"

if [ -z "$ROS_DISTRO" ]; then
  source /opt/ros/jazzy/setup.bash
fi

colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

echo ""
echo "built. now run:"
echo "  source \"$WS/install/setup.bash\""
