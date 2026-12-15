#!/usr/bin/env bash
# Build the simulated reef and the MARVIS package.  (AMROV must already be built.)
set -e
cd "$(dirname "$0")/.."
PYTHONNOUSERSITE=1 python3 -I ros2_ws/src/marvis/sim/make_world.py
source env.sh
cd ros2_ws && rm -rf build/marvis install/marvis && colcon build
