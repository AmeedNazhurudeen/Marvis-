#!/usr/bin/env bash
# One-time setup on Ubuntu 22.04 with ROS 2 Humble. Downloads and builds into base/third_party. The first time takes a while.
# First the system packages (needs sudo):
#   sudo apt install gazebo libgazebo-dev ros-humble-{gazebo-ros-pkgs,xacro,robot-state-publisher,joint-state-publisher,laser-geometry,tf2-geometry-msgs} \
#                    python3-opencv python3-numpy python3-pip libeigen3-dev protobuf-compiler libprotobuf-dev git
# Usage: tools/setup.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; BASE="$ROOT/base"; TP="$BASE/third_party"; mkdir -p "$TP"

# Python packages, kept inside this folder
python3 -m pip install --target "$TP/pylib" --no-deps pymavlink fastcrc bluerobotics-ping pyserial "empy==3.3.4" pexpect ptyprocess future lxml

# ArduSub: the autopilot firmware, run as software-in-the-loop (GPL-3.0, not redistributed here)
export ARDUPILOT_HOME="${ARDUPILOT_HOME:-$TP/ardupilot}"
if [ ! -x "$ARDUPILOT_HOME/build/sitl/bin/ardusub" ]; then
  [ -d "$ARDUPILOT_HOME" ] || git clone --depth 1 --branch Sub-4.7.3 --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot.git "$ARDUPILOT_HOME"
  (cd "$ARDUPILOT_HOME" && PYTHONPATH="$TP/pylib" ./waf configure --board sitl && PYTHONPATH="$TP/pylib" ./waf sub)
fi

set +u; source /opt/ros/humble/setup.bash; set -u
(cd "$BASE/ros2_ws" && colcon build)

# UUV Simulator for Gazebo 11 (Plankton, Apache-2.0): thrusters, water forces, DVL
if [ ! -d "$TP/plankton" ]; then
  git init -q "$TP/plankton"
  git -C "$TP/plankton" fetch -q --depth 1 https://github.com/Liquid-ai/Plankton.git 47dab94c5fe6c61758a1447f2a758c2165c605e2
  git -C "$TP/plankton" checkout -q FETCH_HEAD
  git -C "$TP/plankton" apply "$BASE/uuv_ws/patches/plankton-humble.patch"           # small fixes for Humble and the DVL
fi
for p in uuv_gazebo_plugins/uuv_gazebo_plugins uuv_gazebo_plugins/uuv_gazebo_ros_plugins uuv_gazebo_plugins/uuv_gazebo_ros_plugins_msgs \
         uuv_gazebo_worlds uuv_sensor_plugins/uuv_sensor_ros_plugins uuv_sensor_plugins/uuv_sensor_ros_plugins_msgs; do
  ln -sfn "../../third_party/plankton/$p" "$BASE/uuv_ws/src/$(basename "$p")"
done
# -j4 and the gold linker: with more jobs the build runs out of memory, and the default linker can hang
(cd "$BASE/uuv_ws" && MAKEFLAGS=-j4 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
   -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=gold -DCMAKE_MODULE_LINKER_FLAGS=-fuse-ld=gold -DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=gold)

"$ROOT/tools/build.sh"
echo "Done. Next:  tools/start.sh    then open http://127.0.0.1:8082"
