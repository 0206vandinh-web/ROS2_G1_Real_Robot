#!/bin/bash
set -eo pipefail

cd "$HOME/A3/G1_Real_Robot"

source /opt/ros/humble/setup.bash

unset CYCLONEDDS_URI

export ROS_DOMAIN_ID=93
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

/usr/bin/python3 maps/live_3d/view_saved.py &

MAP_PID=$!

cleanup() {
    kill "$MAP_PID" 2>/dev/null || true
    wait "$MAP_PID" 2>/dev/null || true
}

trap cleanup EXIT
trap 'exit 130' INT TERM

sleep 2

kill -0 "$MAP_PID" 2>/dev/null || {
    echo "MAP PUBLISHER FAILED"
    exit 1
}

rviz2 -d "$PWD/maps/live_3d/saved_map.rviz"
