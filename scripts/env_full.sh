#!/usr/bin/env bash

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

source "$ROOT/scripts/env.sh" "$@" || return 1

if [[ -f "$ROOT/vendor/livox_ws/install/local_setup.bash" ]]; then
    source "$ROOT/vendor/livox_ws/install/local_setup.bash"
fi

cd "$ROOT"

echo "ROS_DISTRO=$ROS_DISTRO"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "G1_REAL_NIC=${G1_REAL_NIC:-offline}"
