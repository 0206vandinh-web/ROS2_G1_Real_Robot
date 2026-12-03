#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
[[ -n ${G1_REAL_NIC:-} ]] || { echo 'Source scripts/env.sh real NIC first'; exit 1; }
MAP=${1:?Specify actual map yaml}; PARAMS=${2:?Specify validated real Nav2 params yaml}
[[ -f "$MAP" && -f "$PARAMS" ]] || exit 2
exec ros2 launch nav2_bringup bringup_launch.py use_sim_time:=False slam:=False autostart:=True use_composition:=False map:="$(realpath "$MAP")" params_file:="$(realpath "$PARAMS")"
