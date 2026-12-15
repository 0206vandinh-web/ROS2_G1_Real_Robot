#!/bin/bash
set -eo pipefail

cd "$HOME/A3/G1_Real_Robot"

source /opt/ros/humble/setup.bash

unset CYCLONEDDS_URI

export ROS_DOMAIN_ID=93
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

mkdir -p maps/live_3d/logs

LOG="maps/live_3d/logs/structure.log"

/usr/bin/python3 -u maps/live_3d/structure.py > "$LOG" 2>&1 &

PID=$!

cleanup() {
    kill "$PID" 2>/dev/null || true
    wait "$PID" 2>/dev/null || true
}

trap cleanup EXIT
trap 'exit 130' INT TERM

echo "Extracting 3D wall structures..."

for ((i=0;i<300;i++)); do

    if ! kill -0 "$PID" 2>/dev/null; then
        cat "$LOG"
        exit 1
    fi

    if grep -q "3D STRUCTURE VIEW: READY" "$LOG"; then
        break
    fi

    sleep 1
done

cat "$LOG"

if ! grep -q "3D STRUCTURE VIEW: READY" "$LOG"; then
    echo "STRUCTURE PROCESSING TIMEOUT"
    exit 1
fi

rviz2 -d "$PWD/maps/live_3d/structure.rviz"

