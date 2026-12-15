#!/bin/bash
set -e

cd "$HOME/A3/G1_Real_Robot"

source scripts/env_full.sh real eth1

export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/private/cyclonedds_real_wifi.xml"

exec /usr/bin/python3 maps/live_3d/mapping.py \
--ros-args \
-r /tf:=/g1_viz/tf \
-r /tf_static:=/g1_viz/tf_static
