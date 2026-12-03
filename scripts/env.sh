#!/usr/bin/env bash
# source scripts/env.sh offline OR source scripts/env.sh real NIC
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/humble/setup.bash
if [[ -f "$ROOT/vendor/unitree_ros2/cyclonedds_ws/install/local_setup.bash" ]]; then
 source "$ROOT/vendor/unitree_ros2/cyclonedds_ws/install/local_setup.bash"
fi
unset CYCLONEDDS_URI
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ "${1:-offline}" == real ]]; then
 NIC=${2:-}
 [[ -n "$NIC" && "$NIC" != lo && -d "/sys/class/net/$NIC" ]] || { echo 'Specify actual robot-facing NIC'; return 1; }
 export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
 export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$NIC\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
 export G1_REAL_NIC="$NIC"
else
 export ROS_DOMAIN_ID=67 ROS_LOCALHOST_ONLY=1
 unset G1_REAL_NIC
fi
cd "$ROOT"
