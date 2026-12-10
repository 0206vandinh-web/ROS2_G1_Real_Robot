#!/usr/bin/env bash
set -eo pipefail
umask 077
cd "$(dirname "$0")/.."
mode=${1:-check}; shift || true
case "$mode" in
 check) [[ -z ${G1_REAL_NIC:-} ]] || { echo 'Use disconnected offline shell'; exit 2; }; /usr/bin/python3 -m unittest discover -s G1_Prearrival_V2 -p 'test_*.py' -v; ;;
 probe|hardware|nav)
   NIC=${1:?Specify confirmed robot-facing NIC}; shift
   [[ "$NIC" != lo && -d /sys/class/net/$NIC ]] || exit 2
   source scripts/env_full.sh real "$NIC"
   [[ ${G1_REAL_NIC:-} == "$NIC" && ${ROS_DOMAIN_ID:-} == 0 && ${ROS_LOCALHOST_ONLY:-} == 0 ]] || exit 2
   if [[ "$mode" == probe ]]; then timeout 25s bash scripts/probe.sh "$NIC"; else /usr/bin/python3 G1_Prearrival_V2/diagnose.py "$mode" "$@"; fi ;;
 mock-task) [[ -z ${G1_REAL_NIC:-} ]] || exit 2; exec .venv/g1_api/bin/python G1_Prearrival_V2/mock_task.py ;;
 api-mock) [[ -z ${G1_REAL_NIC:-} ]] || exit 2; exec bash scripts/run_integration.sh mock "$@" ;;
 api-readonly) exec bash scripts/run_integration.sh real-readonly "$@" ;;
 observer-token) # Never print credentials. Write ONLY observer token, private file.
  /usr/bin/python3 - <<'PY2'
import json,os
from pathlib import Path
p=Path('logs/g1_api_tokens.json');t=json.loads(p.read_text())['observer'];out=Path('logs/g1_v2_observer.token');fd=os.open(out,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
with os.fdopen(fd,'w') as f:f.write(t+'\n')
print(out, '(private; only send via approved secure channel; delete after transfer)')
PY2
  ;;
 *) echo 'check | probe NIC | hardware NIC [topics] | nav NIC [topics] | api-mock | api-readonly | observer-token'; exit 2;;
esac
