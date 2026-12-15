#!/usr/bin/env bash
# Start MARVIS in the simulator, in the background.  tools/start.sh [gui:=false]     Stop: tools/stop.sh
cd "$(dirname "$0")/.." && source env.sh && mkdir -p run data
[ -f run/marvis.pid ] && kill -0 "$(cat run/marvis.pid)" 2>/dev/null && { echo "already running; tools/stop.sh first"; exit 1; }
setsid ros2 launch marvis marvis.launch.py "$@" > run/launch.log 2>&1 &
echo $! > run/marvis.pid; echo "started. Open http://127.0.0.1:${MARVIS_GUI_PORT:-8082}   (log: run/launch.log)"
