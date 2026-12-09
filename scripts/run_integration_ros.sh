#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
mode=${1:?mock-server|status-offline|status-real}; shift
case "$mode" in
  mock-server) source scripts/integration_ros_env.sh; exec /usr/bin/python3 -m integration.g1_robot_api.ros_mock_server ;;
  status-offline) source scripts/integration_ros_env.sh; exec /usr/bin/python3 -m integration.g1_robot_api.ros_status --mode offline "$@" ;;
  status-real) NIC=${1:?actual NIC from site}; shift; source scripts/env_full.sh real "$NIC"; exec /usr/bin/python3 -m integration.g1_robot_api.ros_status --mode real-readonly "$@" ;;
  *) exit 2 ;;
esac
