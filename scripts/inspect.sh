#!/usr/bin/env bash
source "$(dirname "$0")/env.sh" real "${1:?NIC required}" || exit 1
ip -br addr
ros2 node list
ros2 topic list -t
ros2 service list -t
for t in /lowstate /odom /scan /tf /tf_static; do echo "===== $t ====="; ros2 topic info "$t" -v; done
