#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
[[ -z ${G1_REAL_NIC:-} ]] || { echo 'Use offline shell; real NIC detected'; exit 2; }
unset PYTHONHOME PYTHONPATH
V=.venv/g1_api
if [[ ! -x "$V/bin/python" ]]; then
  /usr/bin/python3 -m venv "$V" || { echo 'If venv support is missing: sudo apt install python3-venv'; exit 1; }
fi
# Reuse installed dependencies if exact versions already match; do not redownload.
if ! "$V/bin/python" -c 'from importlib.metadata import version; from pathlib import Path; assert all(version(n)==v for n,v in (line.split("==") for line in Path("integration/requirements-api.txt").read_text().splitlines() if line and not line.startswith("#")))' 2>/dev/null; then
  "$V/bin/python" -m pip install --disable-pip-version-check --retries 5 --timeout 60 -r integration/requirements-api.txt
fi
"$V/bin/python" -m pip check
umask 077
mkdir -p logs
"$V/bin/python" - <<'PY'
import json,secrets,os
from pathlib import Path
p=Path('logs/g1_api_tokens.json')
if not p.exists():
    fd=os.open(p,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
    with os.fdopen(fd,'w') as f:json.dump({k:secrets.token_urlsafe(32) for k in ('operator','dispatcher','observer')},f)
os.chmod(p,0o600)
print('Local tokens ready (not printed). API binds only to localhost.')
PY
