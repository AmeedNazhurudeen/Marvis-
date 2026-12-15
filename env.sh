# source this:  ROS 2 Humble + the base (drivers, guidance, simulator) + MARVIS. Own ROS domain, this computer only.
MARVIS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; export MARVIS_ROOT
BASE="$MARVIS_ROOT/base"
source /opt/ros/humble/setup.bash
export ARDUPILOT_HOME="${ARDUPILOT_HOME:-$BASE/third_party/ardupilot}" MAVLINK20=1
export PYTHONPATH="$BASE/third_party/pylib${PYTHONPATH:+:$PYTHONPATH}"
for f in "$BASE/ros2_ws/install/local_setup.bash" "$BASE/uuv_ws/install/local_setup.bash" "$MARVIS_ROOT/ros2_ws/install/local_setup.bash"; do [ -f "$f" ] && source "$f"; done
export PYTHONNOUSERSITE=1                 # Ubuntu 22.04's OpenCV 4.5 / NumPy 1.21, not newer copies from ~/.local
export ROS_DOMAIN_ID=80 ROS_LOCALHOST_ONLY=1
export MARVIS_DATA="$MARVIS_ROOT/data" MARVIS_MODELS="$MARVIS_ROOT/models" AMROV_DATA_DIR="$MARVIS_ROOT/data/screen"
export AMROV_SIM_DVL_SCALE="${AMROV_SIM_DVL_SCALE:-1.01}" AMROV_SIM_DVL_MISALIGN="${AMROV_SIM_DVL_MISALIGN:-0.5}"   # simulated DVL error
