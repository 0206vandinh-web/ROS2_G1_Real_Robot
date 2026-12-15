#!/usr/bin/env bash
# No motion command is emitted by this bundle.
D=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$D/../.." && pwd)
cd "$ROOT" || exit 1
ACTION=${1:-help}; shift || true
if [[ "$ACTION" == help ]]; then
  echo 'network | probe | odom | scan | model | inspect | rviz [odom|lidar|model|map] | check | mapping | save | all'; exit 0
fi
unset CYCLONEDDS_URI
NIC=$(ip -o -4 addr show | awk '$4=="192.168.123.99/24"{print $2;exit}')
if [[ -z "$NIC" ]]; then echo 'ERROR: restore Windows WLAN 192.168.123.99 first'; ip -br -4 addr; exit 1; fi
if [[ "$ACTION" == network ]]; then
  sudo ip route replace 192.168.123.0/24 dev "$NIC" src 192.168.123.99 metric 10 || exit 1
fi
for peer in 192.168.123.161 192.168.123.164; do
  route=$(ip -4 route get "$peer") || exit 1
  echo "$route"
  if [[ "$route" != *'src 192.168.123.99'* || "$route" == *' via '* ]]; then echo 'ERROR: run network action first'; exit 1; fi
done
source "$ROOT/scripts/env_full.sh" real "$NIC" || exit 1
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp G1_REAL_NIC="$NIC"
DDS_FILE="$ROOT/private/cyclonedds_real_wifi.xml"
[[ -s "$DDS_FILE" ]] || { echo "ERROR: missing $DDS_FILE (restore original verified XML)"; exit 1; }
export CYCLONEDDS_URI="file://$DDS_FILE"
export G1_VIZ_DIR="$D" G1_PROJECT_ROOT="$ROOT"
echo "NIC=$NIC DOMAIN=$ROS_DOMAIN_ID URI=$CYCLONEDDS_URI"
TF_REMAP=(-r /tf:=/g1_viz/tf -r /tf_static:=/g1_viz/tf_static)
case "$ACTION" in
 network)
  ip -br -4 addr
  ping -I 192.168.123.99 -c 2 -W 1 192.168.123.161 || true
  ping -I 192.168.123.99 -c 2 -W 1 192.168.123.164 || true
  timeout 5s ros2 daemon stop || true
  timeout 20s ros2 topic list -t --no-daemon --spin-time 5
  ;;
 probe) exec /usr/bin/python3 "$D/bridge.py" probe ;;
 odom) exec /usr/bin/python3 "$D/bridge.py" odom --ros-args "${TF_REMAP[@]}" ;;
 scan)
  args=(); while IFS= read -r -d '' arg; do args+=("$arg"); done < <(/usr/bin/python3 "$D/configure.py" scan)
  [[ ${#args[@]} -gt 0 ]] || { echo 'ERROR: scan parameters'; exit 1; }
  exec ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args -r cloud_in:=/g1_viz/cloud -r scan:=/g1_viz/scan "${TF_REMAP[@]}" "${args[@]}"
  ;;
 inspect) exec /usr/bin/python3 "$D/configure.py" inspect ;;
 model) exec /usr/bin/python3 "$D/bridge.py" model --ros-args "${TF_REMAP[@]}" ;;
 rviz)
  mode=${1:-odom}; /usr/bin/python3 "$D/configure.py" rviz "$mode" || exit 1
  exec rviz2 -d "$D/$mode.rviz" --ros-args "${TF_REMAP[@]}"
  ;;
 check) exec /usr/bin/python3 "$D/bridge.py" check --ros-args "${TF_REMAP[@]}" ;;
 mapping)
  /usr/bin/python3 "$D/configure.py" mapping || exit 1
  /usr/bin/python3 "$D/bridge.py" mapping_check --ros-args "${TF_REMAP[@]}" || exit 1
  exec ros2 launch "$D/mapping.launch.py"
  ;;
 save)
  mkdir -p "$ROOT/maps"
  target="$ROOT/maps/g1_site_$(date +%Y%m%d_%H%M%S)"
  timeout 30s ros2 run nav2_map_server map_saver_cli -t /g1_viz/map -f "$target" || exit 1
  echo "Saved $target.yaml and image"
  ;;
 all)
  /usr/bin/python3 "$D/bridge.py" probe || exit 1
  pids=()
  cleanup(){ for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
  trap cleanup EXIT; trap 'exit 130' INT TERM
  for action in odom scan model; do bash "$D/run.sh" "$action" & pids+=("$!"); done
  bash "$D/run.sh" rviz "${1:-odom}" & view=$!; pids+=("$view")
  wait "$view"
  ;;
 *) echo "Unknown action $ACTION"; exit 1 ;;
esac
