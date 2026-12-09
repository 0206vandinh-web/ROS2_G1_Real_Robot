#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
[[ -z ${G1_REAL_NIC:-} ]] || { echo 'Disconnect robot, use offline shell'; exit 2; }
unset PYTHONPATH PYTHONHOME
/usr/bin/python3 -c 'import ast;from pathlib import Path;[ast.parse(p.read_text(),filename=str(p),feature_version=(3,10)) for p in Path("integration").rglob("*.py")]; print("[PASS] Python 3.10 syntax")'
/usr/bin/python3 -m unittest discover -s tests -p 'test_integration_core.py' -v
.venv/g1_api/bin/python -m unittest discover -s tests -p 'test_integration_http.py' -v
/usr/bin/python3 -m unittest discover -s tests -p 'test_safety_policy.py' -v
/usr/bin/python3 -c 'import json;from pathlib import Path;p=json.loads(Path("config/safety_candidate.json").read_text());assert p["site_validated"] is False and p["stop_radius_m"] is None and p["positive_inf_means_clear"] is None;print("[PASS] Site safety lock unchanged")'
echo '[PASS] integration core/API and existing safety units. ROS private Action smoke and 8/8 preflight are separate.'
