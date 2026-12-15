#!/bin/bash
set -eo pipefail

cd "$HOME/A3/G1_Real_Robot"

source /opt/ros/humble/setup.bash
unset CYCLONEDDS_URI

export ROS_DOMAIN_ID=93
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

export VIEW_MODE="${1:-3d}"
export FLOOR_Z="${FLOOR_Z:-0.0}"

/usr/bin/python3 - <<'PY'
import os
import yaml
import numpy as np
from pathlib import Path

root = Path("maps/live_3d")
src = root / "g1_3d_20261215_165743.ply"

with src.open("rb") as f:
    while True:
        line = f.readline()
        if not line:
            raise RuntimeError("Invalid PLY")
        if line.strip() == b"end_header":
            break

    p = np.fromfile(f,dtype="<f4").reshape(-1,3)

p = p[np.isfinite(p).all(axis=1)]

mode = os.environ["VIEW_MODE"]
floor = float(os.environ["FLOOR_Z"])

print("ORIGINAL POINTS:",len(p))
print("Z PERCENTILES:",
      np.percentile(p[:,2],[1,10,25,50,75,90,99]))

if mode == "slice":
    low,high = floor+0.85,floor+1.25
else:
    low,high = floor+0.25,floor+2.10

p = p[(p[:,2]>=low)&(p[:,2]<=high)]

if len(p)<100:
    raise RuntimeError("Height filter removed too many points")

p = np.ascontiguousarray(p,dtype="<f4")

out = root / "g1_clear_map.ply"

with out.open("wb") as f:
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {len(p)}\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "end_header\n"
    )
    f.write(header.encode())
    f.write(p.tobytes())

print("FILTERED POINTS:",len(p))
print("HEIGHT RANGE:",low,high)
print("MAP FILTER: PASS")

s = (root/"view_saved.py").read_text()

s = s.replace(
    "maps/live_3d/g1_3d_20261215_165743.ply",
    "maps/live_3d/g1_clear_map.ply"
)

(root/"view_clear.py").write_text(s)

cfg = yaml.safe_load(
    (root/"saved_map.rviz").read_text()
)

vm = cfg["Visualization Manager"]

vm["Global Options"]["Background Color"] = "20; 23; 28"
vm["Global Options"]["Fixed Frame"] = "saved_map"

for d in vm["Displays"]:

    if d.get("Class","").endswith("/Grid"):
        d["Enabled"] = False
        d["Value"] = False

    if d.get("Class","").endswith("/PointCloud2"):
        d["Name"] = "G1 Clear Environment Map"
        d["Style"] = "Points"
        d["Size (Pixels)"] = 2
        d["Alpha"] = 1.0
        d["Color Transformer"] = "FlatColor"
        d["Color"] = "220; 230; 235"
        d["Decay Time"] = 0

lo = np.percentile(p,2,axis=0)
hi = np.percentile(p,98,axis=0)
center = (lo+hi)/2
extent = max(hi[0]-lo[0],hi[1]-lo[1])

vm["Views"]["Current"] = {
    "Class": "rviz_default_plugins/Orbit",
    "Name": "Clear Wall View",
    "Distance": float(max(6,extent*1.4)),
    "Pitch": 1.5 if mode=="slice" else 0.45,
    "Yaw": 0.8,
    "Target Frame": "<Fixed Frame>",
    "Focal Point": {
        "X": float(center[0]),
        "Y": float(center[1]),
        "Z": float(center[2])
    }
}

(root/"clear_map.rviz").write_text(
    yaml.safe_dump(cfg,sort_keys=False)
)

print("CLEAR MAP RVIZ CONFIG: PASS")
PY

/usr/bin/python3 maps/live_3d/view_clear.py &

MAP_PID=$!

cleanup() {
    kill "$MAP_PID" 2>/dev/null || true
    wait "$MAP_PID" 2>/dev/null || true
}

trap cleanup EXIT
trap 'exit 130' INT TERM

sleep 2

kill -0 "$MAP_PID" 2>/dev/null || {
    echo "MAP PUBLISHER FAILED"
    exit 1
}

rviz2 -d "$PWD/maps/live_3d/clear_map.rviz"

