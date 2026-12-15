import os
import numpy as np
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.qos import DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

if os.environ.get("ROS_DOMAIN_ID") != "0":
    raise SystemExit("ERROR: ROS_DOMAIN_ID must be 0")

path = Path("maps/experimental/g1_trial_3d.ply")

if not path.exists():
    raise SystemExit("ERROR: PLY map not found")

with path.open("rb") as f:
    count = None
    while True:
        line = f.readline()
        if not line:
            raise SystemExit("ERROR: invalid PLY header")
        if line.startswith(b"element vertex"):
            count = int(line.split()[-1])
        if line.strip() == b"end_header":
            break

    p = np.fromfile(f, dtype="<f4").reshape(-1,3)

if count != len(p):
    raise SystemExit("ERROR: invalid PLY point count")

p = p[np.isfinite(p).all(axis=1)]

# Display downsampling only.
# Original PLY map remains unchanged.
if len(p) > 120000:
    rng = np.random.default_rng(42)
    p = p[rng.choice(len(p),120000,replace=False)]

p = np.ascontiguousarray(p,dtype="<f4")

rclpy.init()
node = Node("g1_live_static_map")

qos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

pub = node.create_publisher(
    PointCloud2,
    "/g1_viz/history_cloud_map",
    qos
)

msg = PointCloud2()
msg.header.frame_id = "odom"
msg.height = 1
msg.width = len(p)
msg.fields = [
    PointField(
        name=n,
        offset=i*4,
        datatype=PointField.FLOAT32,
        count=1
    )
    for i,n in enumerate(("x","y","z"))
]

msg.point_step = 12
msg.row_step = len(p)*12
msg.is_bigendian = False
msg.is_dense = True
msg.data = p.tobytes()

pub.publish(msg)

print("LIVE 3D MAP: PASS",flush=True)
print("MAP POINTS:",len(p),flush=True)
print("FRAME: odom",flush=True)
print("TOPIC: /g1_viz/history_cloud_map",flush=True)

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
