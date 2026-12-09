#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
mode=${1:-mock}; shift || true
case "$mode" in
  mock) [[ -z ${G1_REAL_NIC:-} ]] || { echo 'Use offline shell'; exit 2; } ;;
  offline) source scripts/integration_ros_env.sh; export G1_API_ROS_PYTHONPATH="${PYTHONPATH:-}" ;;
  real-readonly) : ;; # No ROS connections from API process; separate read-only telemetry process.
  *) echo 'Usage: run_integration.sh mock|offline|real-readonly [--port PORT]'; exit 2 ;;
esac
unset PYTHONHOME PYTHONPATH
exec .venv/g1_api/bin/python -m integration.g1_robot_api.api --mode "$mode" "$@"
