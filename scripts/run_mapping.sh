#!/usr/bin/env bash
set -e
[[ -n ${G1_REAL_NIC:-} ]] || { echo 'Source scripts/env.sh real NIC first'; exit 1; }
exec ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false "$@"
