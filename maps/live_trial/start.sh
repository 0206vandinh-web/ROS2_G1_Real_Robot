#!/bin/bash
set -eo pipefail

cd "$HOME/A3/G1_Real_Robot"

source scripts/env_full.sh real eth1
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/private/cyclonedds_real_wifi.xml"

/usr/bin/python3 - <<'PY'
import yaml
from pathlib import Path

c = yaml.safe_load(
    Path("maps/experimental/slam.yaml").read_text()
)

v = c["slam_toolbox"]["ros__parameters"]

v.update({
    "odom_frame":"trial_live_odom",
    "map_frame":"map",
    "base_frame":"trial_laser_base",
    "scan_topic":"/scan",
    "mode":"mapping",
    "use_sim_time":False,
    "resolution":0.05,
    "map_update_interval":1.0
})

Path("maps/live_trial/slam.yaml").write_text(
    yaml.safe_dump(c,sort_keys=False)
)

print("LIVE SLAM CONFIG: PASS")
PY

mkdir -p maps/live_trial/logs

pids=()

cleanup() {
    for pid in "${pids[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
}

trap cleanup EXIT
trap 'exit 130' INT TERM

(
    source maps/experimental/env.sh
    export ROS_DOMAIN_ID=92

    exec setsid ros2 launch slam_toolbox online_async_launch.py \
        use_sim_time:=false \
        slam_params_file:="$PWD/maps/live_trial/slam.yaml"
) > maps/live_trial/logs/slam.log 2>&1 &

pids+=("$!")

(
    source maps/experimental/env.sh
    export ROS_DOMAIN_ID=92

    exec setsid rviz2 \
        -d "$PWD/maps/experimental/g1_mapping.rviz"
) > maps/live_trial/logs/rviz.log 2>&1 &

pids+=("$!")

/usr/bin/python3 maps/live_trial/input.py
