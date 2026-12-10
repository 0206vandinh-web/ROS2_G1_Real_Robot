#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
ROOT=${G1_A_ROOT:-$(dirname "$HERE")}
PY=/usr/bin/python3
MODE=${1:-check}; VIEW=${2:-all}
# Runtime files outside the source tree. Restrict the directory to the local user.
umask 077
RUN=${G1_TWIN_RUN:-$HOME/.cache/g1_digital_twin}
mkdir -p "$RUN"
STATE="$RUN/state.json"
MODEL=${G1_TWIN_URDF:-}
if [[ -z "$MODEL" ]]; then MODEL=$(find "$ROOT/logs" -type f -name PREVIEW_ONLY_g1_mode15.urdf 2>/dev/null | sort -r | head -n1 || true); fi
SCENE=${G1_TWIN_MJCF:-}
if [[ -z "$SCENE" ]]; then SCENE=$(find "$ROOT/vendor" "$HOME/A3" "$HOME/work" -type f -path '*/g1/scene_29dof.xml' 2>/dev/null | head -n1 || true); fi
MJ_PY=${G1_TWIN_MJ_PY:-$ROOT/.venv/g1_twin_mujoco/bin/python}
if [[ ! -x "$MJ_PY" ]]; then MJ_PY=$PY; fi
PLUGIN="$RUN/gazebo-build/libg1_twin_mirror.so"
if [[ "$MODE" == check ]]; then
  printf 'ROOT=%s\nURDF=%s\nMJCF=%s\nMuJoCo Python=%s\nRuntime=%s\n' "$ROOT" "${MODEL:-MISSING}" "${SCENE:-MISSING}" "$MJ_PY" "$RUN"
  for x in rviz2 gazebo gzserver gzclient gz ign cmake; do command -v "$x" || true; done
  "$MJ_PY" -c 'import mujoco; print("MuJoCo",mujoco.__version__)' 2>/dev/null || echo 'MuJoCo Python missing'
  pkg-config --modversion gazebo 2>/dev/null || echo 'Gazebo Classic development files missing (or pkg-config unavailable)'
  echo 'Gazebo adapter: Classic 11 only. Modern gz/ign needs a separate adapter.'
  exit 0
fi
if [[ "$MODE" == setup-mujoco ]]; then
  if ! "$MJ_PY" -c 'import mujoco; import mujoco.viewer' >/dev/null 2>&1; then
    "$PY" -m venv "$ROOT/.venv/g1_twin_mujoco"
    "$ROOT/.venv/g1_twin_mujoco/bin/python" -m pip install 'mujoco>=3.3,<4'
  fi
  if [[ -z "$SCENE" ]]; then
    mkdir -p "$ROOT/vendor"
    if [[ -e "$ROOT/vendor/unitree_mujoco" ]]; then echo 'Existing vendor/unitree_mujoco but no scene_29dof.xml; inspect manually, not overwriting'; exit 1; fi
    git clone --depth 1 https://github.com/unitreerobotics/unitree_mujoco.git "$ROOT/vendor/unitree_mujoco"
  fi
  echo 'Run check again. Do not commit vendor assets or .venv.'; exit 0
fi
if [[ "$MODE" == build-gazebo ]]; then
  command -v gzserver >/dev/null || { echo 'Gazebo Classic 11 missing'; exit 1; }
  cmake -S "$HERE/gazebo" -B "$RUN/gazebo-build"
  cmake --build "$RUN/gazebo-build" -j2
  exit 0
fi
[[ -n "$MODEL" && -f "$MODEL" ]] || { echo 'G1 preview URDF missing: run original disconnected preflight, or set G1_TWIN_URDF'; exit 1; }
MODEL=$(realpath "$MODEL")
if [[ "$MODE" == observe ]]; then
  [[ -n ${G1_TWIN_URDF:-} && ${ROS_DOMAIN_ID:-} == 0 && ${ROS_LOCALHOST_ONLY:-} == 0 && -n ${G1_REAL_NIC:-} && ${G1_REAL_NIC:-} != lo ]] || { echo "Real observer requires confirmed real environment and explicit reviewed URDF"; exit 2; }
  # Explicitly preserve operator-selected real domain and environment. No control or synthetic ROS publishers.
  [[ ${G1_TWIN_OBSERVE_CONFIRMED:-} == YES ]] || { echo 'Review actual topics, timestamps, model and frames first. Set G1_TWIN_OBSERVE_CONFIRMED=YES explicitly.'; exit 1; }
  shift
  exec 9>"$RUN/observer.lock"
  flock -n 9 || { echo "Observer already running"; exit 1; }
  exec "$PY" "$HERE/source.py" observe --model "$MODEL" --state "$STATE" --confirmed "$@"
fi
[[ "$MODE" == demo || "$MODE" == view ]] || { echo 'Usage: run.sh check|setup-mujoco|build-gazebo|demo [rviz|gazebo|mujoco|all]|view [rviz|gazebo|mujoco|all]|observe [topic options]'; exit 1; }
[[ "$VIEW" =~ ^(rviz|gazebo|mujoco|all)$ ]] || exit 1
# Existing script may refer to unset ROS variables, source without nounset.
set +u
cd "$ROOT"
source scripts/env_full.sh offline
set -u
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1
exec 8>"$RUN/viewer.lock"
flock -n 8 || { echo "Another viewer session is running"; exit 1; }
export GAZEBO_MODEL_DATABASE_URI=""
PIDS=(); REC_PID=""; WORK=$(mktemp -d "$RUN/view.XXXXXX")
cleanup(){ trap - EXIT INT TERM; if [[ -n "$REC_PID" ]]; then kill -TERM "$REC_PID" 2>/dev/null || true; wait "$REC_PID" 2>/dev/null || true; fi; for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; for p in "${PIDS[@]}"; do wait "$p" 2>/dev/null || true; done; rm -rf -- "$WORK"; }
trap cleanup EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
# Check all requested backends before starting source; don't silently omit one.
if [[ "$VIEW" == all || "$VIEW" == gazebo ]]; then
  command -v gzserver >/dev/null && command -v gzclient >/dev/null && [[ -f "$PLUGIN" ]] || { echo 'Gazebo Classic 11 / compiled plugin missing. Run check and build-gazebo.'; exit 1; }
fi
if [[ "$VIEW" == all || "$VIEW" == mujoco ]]; then
  [[ -n "$SCENE" && -f "$SCENE" ]] && "$MJ_PY" -c 'import mujoco, mujoco.viewer' || { echo 'MuJoCo or official 29dof scene missing. Run setup-mujoco.'; exit 1; }
fi
if [[ "$MODE" == demo ]]; then
  # Use a private session file so an observer cannot be accidentally overwritten.
  STATE="$WORK/state.json"
  "$PY" "$HERE/source.py" demo --model "$MODEL" --state "$STATE" & PIDS+=("$!")
else
  [[ -s "$STATE" ]] || { echo 'No observed state file. Start read-only observer first.'; exit 1; }
fi
for i in {1..60}; do
  if "$PY" -c 'import sys,json,time; s=json.load(open(sys.argv[1])); assert s["valid"] and 0<=time.time()-s["wall_time"]<1.5' "$STATE" 2>/dev/null; then break; fi
  sleep .2
  [[ "$i" != 60 ]] || { echo 'No fresh state'; exit 1; }
done
if [[ "$VIEW" == all || "$VIEW" == rviz ]]; then
  "$PY" - "$MODEL" "$WORK" <<'PY'
import sys,yaml
from pathlib import Path
m,w=map(Path,sys.argv[1:]); (w/'rsp.yaml').write_text(yaml.safe_dump({'robot_state_publisher':{'ros__parameters':{'robot_description':m.read_text(),'frame_prefix':'','use_sim_time':False}}}))
PY
  RSP="$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher"
  "$RSP" --ros-args --params-file "$WORK/rsp.yaml" -r joint_states:=/twin/joint_states & PIDS+=("$!")
  "$PY" "$HERE/rviz_view.py" "$STATE" & PIDS+=("$!")
  rviz2 -d "$HERE/twin.rviz" & PIDS+=("$!")
fi
if [[ "$VIEW" == all || "$VIEW" == gazebo ]]; then
  "$PY" "$HERE/gazebo_view.py" --model "$MODEL" --state "$STATE" --work "$WORK/gazebo" --plugin "$PLUGIN" & PIDS+=("$!")
fi
if [[ "$VIEW" == all || "$VIEW" == mujoco ]]; then
  "$MJ_PY" "$HERE/mujoco_view.py" --scene "$SCENE" --state "$STATE" & PIDS+=("$!")
fi
if [[ ${G1_TWIN_RECORD:-0} == 1 ]]; then
  REC="$ROOT/logs/twin_snapshot_$(date +%Y%m%d_%H%M%S)_$$.jsonl"
  "$PY" "$ROOT/G1_Prearrival_V2/record.py" --state "$STATE" --output "$REC" & REC_PID=$!
  echo "Recording local display snapshots: $REC"
fi
printf 'Mode=%s | isolated viewer domain 91 | one shared snapshot | Ctrl+C stops all\n' "$MODE"
# Exiting any display or source ends this session; don't leave stale viewers behind.
wait -n "${PIDS[@]}"
