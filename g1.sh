#!/usr/bin/env bash
# G1 A project: read-only visualization / experimental mapping supervisor.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
STATE="$ROOT/.g1_session"
mkdir -p "$STATE"
DDS="$ROOT/private/cyclonedds_real_wifi.xml"
NIC=eth1
IP=192.168.123.99
VIZ=private/g1_full_rviz
PEERS=(192.168.123.161 192.168.123.164)
PIDS=()
NAMES=()
fail(){ printf 'ERROR: %s\n' "$*" >&2; exit 1; }
required=(scripts/env_full.sh "$VIZ/run.sh" "$VIZ/preview_tf.py" "$VIZ/bridge.py" "$VIZ/settings.yaml" "$VIZ/g1_full_optimized.rviz" private/cyclonedds_real_wifi.xml maps/live_3d/mapping.py maps/live_3d/start.sh)
files_check(){
  for f in "${required[@]}"; do [[ -s "$f" ]] || fail "Missing $f"; done
  local f
  for f in scripts/env_full.sh "$VIZ/run.sh" maps/live_3d/start.sh; do bash -n "$f"; done
  /usr/bin/python3 - "$DDS" <<'PY'
import sys, xml.etree.ElementTree as E
r=E.parse(sys.argv[1]).getroot()
for el in r.iter(): el.tag=el.tag.split('}')[-1]
d=r.find('Domain/Discovery')
assert d is not None, 'Discovery missing'
assert d.findtext('ParticipantIndex','').strip()=='auto', 'ParticipantIndex must be auto'
assert int(d.findtext('MaxAutoParticipantIndex','0'))>=19, 'MaxAutoParticipantIndex below validated 19'
assert any(e.get('address')=='192.168.123.99' for e in r.iter('NetworkInterface')), 'DDS interface IP mismatch'
assert {'192.168.123.161','192.168.123.164'} <= {e.get('Address') for e in r.iter('Peer')}, 'DDS peers missing'
print('DDS XML: PASS')
PY
  /usr/bin/python3 - "$VIZ/preview_tf.py" "$VIZ/bridge.py" maps/live_3d/mapping.py <<'PY'
import ast, pathlib, sys
for f in sys.argv[1:]: ast.parse(pathlib.Path(f).read_text(), filename=f)
print('Python syntax: PASS')
PY
}
audit(){
  echo "ROOT=$ROOT"; date -Is; uname -a
  files_check
  [[ -r /opt/ros/humble/setup.bash ]] || fail 'ROS Humble missing'
  ip -br -4 addr
  ip -4 rule show
  for peer in "${PEERS[@]}"; do ip -4 route get "$peer" || true; done
  echo '--- mapping settings (not modified) ---'
  grep -E '^[[:space:]]*(extrinsics_verified|clock_mode|mapping_verified|slam_base_frame|scan_target_frame|model_confirmed):' "$VIZ/settings.yaml" || true
  grep -E '^(VOXEL|MAX_POINTS|MAX_RANGE)[[:space:]]*=' maps/live_3d/mapping.py || true
  echo '--- saved maps and recordings ---'
  find maps -type f \( -name '*.ply' -o -name '*.pgm' -o -name '*.db3' -o -name 'metadata.yaml' \) -printf '%s bytes  %p\n'
  df -h "$ROOT"
  echo 'AUDIT: local files checked; live DDS data not tested by audit.'
}
backup(){
  files_check
  local dst="$HOME/G1_backups" stamp archive
  mkdir -p "$dst"; stamp="$(date +%Y%m%d_%H%M%S)"; archive="$dst/G1_progress_$stamp.tar.gz"
  [[ ! -e "$archive" ]] || fail 'Backup already exists'
  local items=(g1.sh scripts private maps)
  [[ ! -d config ]] || items+=(config)
  audit > "$STATE/audit.txt"
  items+=(.g1_session/audit.txt)
  # Do not archive live log files, caches or the complete vendor/build trees.
  if ! tar --exclude='*/logs' --exclude='*/__pycache__' --exclude='*.tmp' -czf "$archive.partial" "${items[@]}"; then
    fail "Backup incomplete: $archive.partial (stop writers and retry)"
  fi
  tar -tzf "$archive.partial" > "$archive.contents"
  mv "$archive.partial" "$archive"
  sha256sum "$archive" > "$archive.sha256"
  ls -lh "$archive" "$archive.sha256"
  echo "BACKUP: PASS $archive"
}
network(){
  command -v ip >/dev/null || fail 'ip command missing'
  local found
  found=$(ip -o -4 addr show | awk -v a="$IP" '{split($4,p,"/");if(p[1]==a)print $2}')
  [[ "$found" == "$NIC" ]] || fail "$IP is not on $NIC (found: ${found:-none}); restore Windows secondary IP or review changed interface."
  sudo -v
  local i peer pref old
  for i in 0 1; do
    peer=${PEERS[$i]}; pref=$((12390+i))
    old=$(ip -4 rule show | awk -v p="$pref:" '$1==p')
    if [[ -n "$old" ]]; then
      [[ $(printf '%s\n' "$old" | wc -l) -eq 1 && "$old" == *"to $peer lookup 12399"* || $(printf '%s\n' "$old" | wc -l) -eq 1 && "$old" == *"to $peer/32 lookup 12399"* ]] || fail "Unexpected rule $pref: $old; no changes made to this rule"
    fi
    sudo ip -4 route replace "$peer/32" dev "$NIC" scope link src "$IP" table 12399
    [[ -n "$old" ]] || sudo ip -4 rule add pref "$pref" to "$peer/32" lookup 12399
  done
  for peer in "${PEERS[@]}"; do
    local route
    route=$(ip -4 route get "$peer"); echo "$route"
    [[ "$route" == *"src $IP"* && "$route" == *"dev $NIC"* ]] || fail "Wrong route to $peer"
    ping -I "$IP" -c 2 -W 2 "$peer" || fail "$peer not reachable; check robot power and Windows Wi-Fi"
  done
  echo 'NETWORK: PASS'
}
real_env(){
  source "$ROOT/scripts/env_full.sh" real "$NIC"
  export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI="file://$DDS"
}
old_processes(){
  # Only warn/abort; never kill previous manual or unrelated processes.
  /usr/bin/python3 - <<'PY'
import os,pathlib
patterns=('private/g1_full_rviz/bridge.py','private/g1_full_rviz/preview_tf.py','private/g1_full_rviz/record_motion.py','private/g1_full_rviz/record_raw.py','maps/live_3d/mapping.py','maps/live_3d/view_map.py','maps/experimental/live_map.py','maps/live_trial/input.py','g1_full_optimized.rviz','g1_live_3d.rviz','g1_session.rviz')
found=[]
for d in pathlib.Path('/proc').iterdir():
    if not d.name.isdigit(): continue
    try:
        args=(d/'cmdline').read_bytes().split(b'\0')
        if not args: continue
        s=[a.decode(errors='replace') for a in args if a]
        if not s: continue
        exe=os.path.basename(s[0])
        if exe not in ('python','python3','python3.10','rviz2','bash','sh'): continue
        if any(a.endswith(p) for a in s[1:] for p in patterns) or (any(a.endswith('private/g1_full_rviz/run.sh') for a in s[1:]) and any(a in ('odom','model','scan','mapping') for a in s[1:])): found.append((d.name,' '.join(s)))
    except (OSError,PermissionError): pass
for pid,s in found: print(pid,s)
raise SystemExit(bool(found))
PY
}
make_rviz(){
  /usr/bin/python3 - "$1" <<'PY'
import sys,yaml
from pathlib import Path
p=Path('private/g1_full_rviz/g1_full_optimized.rviz')
c=yaml.safe_load(p.read_text()); v=c['Visualization Manager']; v['Global Options']['Fixed Frame']='odom'
v['Tools']=[{'Class':'rviz_default_plugins/'+n} for n in ('Interact','MoveCamera','Select','FocusCamera')]
for d in v['Displays']:
    cls=d.get('Class',''); name=d.get('Name','').lower(); topic=d.get('Topic',{})
    if isinstance(topic,dict): topic=topic.get('Value','')
    if cls.endswith('/Map') or 'historical' in name or 'vendor slam' in name or topic in ('/g1_viz/history_cloud_map','/g1_viz/live_3d_map'):
        d['Enabled']=False; d['Value']=False
    if cls.endswith('/PointCloud2') and topic=='/g1_viz/cloud':
        d.update({'Size (Pixels)':2,'Alpha':0.85,'Decay Time':0.3})
    if cls.endswith('/RobotModel'): d.update({'Enabled':True,'Value':True,'Alpha':1.0})
if sys.argv[1]=='mapping':
    v['Displays'].append({'Class':'rviz_default_plugins/PointCloud2','Name':'Live 3D Map (new session)','Enabled':True,'Value':True,'Topic':{'Value':'/g1_viz/live_3d_map','Reliability Policy':'Reliable','Durability Policy':'Transient Local','History Policy':'Keep Last','Depth':1},'Style':'Points','Size (Pixels)':2,'Alpha':0.8,'Decay Time':0,'Position Transformer':'XYZ','Color Transformer':'AxisColor','Axis':'Z','Autocompute Value Bounds':True})
v['Views']['Current']={'Class':'rviz_default_plugins/Orbit','Name':'G1 Live','Distance':8.0,'Pitch':0.65,'Yaw':0.8,'Target Frame':'<Fixed Frame>','Focal Point':{'X':0.0,'Y':0.0,'Z':0.7}}
Path('.g1_session/g1_session.rviz').write_text(yaml.safe_dump(c,sort_keys=False))
PY
}
launch(){
  local name=$1; shift
  # Reset ignored SIGINT in background children; isolate each process group.
  env --default-signal=INT,QUIT setsid "$@" > "$LOGDIR/$name.log" 2>&1 &
  local pid=$!
  PIDS+=("$pid"); NAMES+=("$name")
  sleep 1
  kill -0 "$pid" 2>/dev/null || { tail -40 "$LOGDIR/$name.log"; fail "$name exited"; }
  [[ $(ps -o pgid= -p "$pid" | tr -d ' ') == "$pid" ]] || fail "Cannot supervise group for $name"
  echo "STARTED $name (PID=$pid)"
}
cleanup(){
  trap - EXIT INT TERM
  echo 'Stopping this session only. Saving mapping if active...'
  local i pid
  # Signal mapping first and stop data sources only after mapping has saved.
  for i in "${!PIDS[@]}"; do
    if [[ ${NAMES[$i]} == mapping ]]; then
      pid=${PIDS[$i]}; kill -INT -- "-$pid" 2>/dev/null || true
      for ((j=0;j<20;j++)); do kill -0 -- "-$pid" 2>/dev/null || break; sleep 1; done
      if kill -0 -- "-$pid" 2>/dev/null; then echo 'WARNING: mapping did not exit on SIGINT; inspect last autosave'; fi
    fi
  done
  for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  sleep 2
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  for pid in "${PIDS[@]}"; do wait "$pid" 2>/dev/null || true; done
  echo "SESSION STOPPED. Logs: $LOGDIR"
  find maps/live_3d -maxdepth 1 -name 'g1_3d_*.ply' -printf '%T@ %p\n' | sort -nr | head -3 || true
}
validate_data(){
  local f="$LOGDIR/check.log" i
  for i in 1 2 3; do
    echo "DATA CHECK $i/3"
    if timeout 75s bash "$VIZ/run.sh" check > "$f" 2>&1; then
      cat "$f"
      if /usr/bin/python3 - "$f" <<'PY'
import re,sys
s=open(sys.argv[1]).read()
for n in ('odom','joint_states','imu','cloud','scan'):
    m=re.search(r'/g1_viz/'+n+r':\s+count=(\d+).*?median_age=([\d.]+)s',s)
    if not m or int(m[1])<1 or float(m[2])>0.5: raise SystemExit(1)
if not re.search(r'valid_ranges=[1-9]\d*',s): raise SystemExit(1)
for n in ('robot_center','livox_frame'):
    if 'TF odom -> '+n+': True' not in s: raise SystemExit(1)
print('PREVIEW DATA GATE: PASS')
PY
      then return 0; fi
    else cat "$f"; fi
    sleep 2
  done
  fail 'Preview data gate failed; no mapping started. Inspect check.log and module logs.'
}
start(){
  local mode=$1
  exec 9>"$STATE/session.lock"; flock -n 9 || fail 'A managed session is already running'
  files_check
  old_processes || fail 'Previous manual visualization/mapping processes detected. Stop them once before starting a managed session.'
  network
  real_env
  make_rviz "$mode"
  LOGDIR="$STATE/$(date +%Y%m%d_%H%M%S)_$mode"; mkdir -p "$LOGDIR"
  ln -sfn "$LOGDIR" "$STATE/latest"
  trap cleanup EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  launch odom bash "$VIZ/run.sh" odom
  launch tf /usr/bin/python3 "$VIZ/preview_tf.py" --ros-args -r /tf:=/g1_viz/tf -r /tf_static:=/g1_viz/tf_static
  launch model bash "$VIZ/run.sh" model
  launch scan bash "$VIZ/run.sh" scan
  validate_data
  launch rviz rviz2 -d "$STATE/g1_session.rviz" --ros-args -r /tf:=/g1_viz/tf -r /tf_static:=/g1_viz/tf_static
  if [[ "$mode" == mapping ]]; then
    launch mapping bash maps/live_3d/start.sh
    echo 'Experimental 3D mapping started. Keep robot stationary until FRAMES increase and RViz map appears.'
  fi
  echo "Logs: $LOGDIR | Ctrl+C to save/stop this session. No robot motion commands are sent."
  local i name pid code last=''
  while true; do
    for i in "${!PIDS[@]}"; do
      name=${NAMES[$i]}; pid=${PIDS[$i]}
      if ! kill -0 "$pid" 2>/dev/null; then
        code=0; wait "$pid" || code=$?
        tail -20 "$LOGDIR/$name.log" || true
        echo "$name exited (code=$code). Stop robot motion using the original remote if moving."
        if [[ "$name" == mapping ]] && grep -q 'MAP POINT LIMIT REACHED' "$LOGDIR/mapping.log"; then
          echo 'Mapping capacity reached. PLY should be saved; visualization continues. Ctrl+C to end.'
          unset 'PIDS[i]' 'NAMES[i]'
        else
          return "$code"
        fi
      fi
    done
    if [[ -f "$LOGDIR/mapping.log" ]]; then
      local line
      line=$(grep -E 'FRAMES:|MAP SAVED:|WAITING FOR VALID|POSE JUMP|DATA INTERRUPTED' "$LOGDIR/mapping.log" | tail -1 || true)
      if [[ -n "$line" && "$line" != "$last" ]]; then echo "$line"; last=$line; fi
    fi
    sleep 1
  done
}
status(){
  ip -br -4 addr
  for p in "${PEERS[@]}"; do ip -4 route get "$p" || true; done
  if [[ -L "$STATE/latest" ]]; then echo "Last session: $(readlink "$STATE/latest")"; fi
  old_processes || true
  echo 'Status above is process/network information, not live data verification.'
}
logs(){
  [[ -d "$STATE/latest" ]] || fail 'No managed-session logs yet'
  for f in "$STATE/latest"/*.log; do [[ -f "$f" ]] || continue; echo "=== $f ==="; tail -30 "$f"; done
}
case "${1:-help}" in
  audit) audit;;
  backup) backup;;
  network) network;;
  start|mapping) start "$1";;
  status) status;;
  logs) logs;;
  view) exec bash maps/live_3d/open_map.sh;;
  *) echo 'Usage: bash g1.sh {audit|backup|network|start|mapping|status|logs|view}';;
esac
