import numpy as np
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)
from sensor_msgs.msg import PointCloud2, PointField

path = Path(
    "maps/live_3d/g1_3d_20261215_165743.ply"
)

with path.open("rb") as f:
    count = None

    while True:
        line = f.readline()

        if not line:
            raise RuntimeError("Invalid PLY header")

        if line.startswith(b"element vertex"):
            count = int(line.split()[-1])

        if line.strip() == b"end_header":
            break

    p = np.fromfile(f,dtype="<f4").reshape(-1,3)

if len(p) != count:
    raise RuntimeError("Invalid point count")

p = p[np.isfinite(p).all(axis=1)]
p = np.ascontiguousarray(p,dtype="<f4")

rclpy.init()
node = Node("g1_saved_map_viewer")

qos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

pub = node.create_publisher(
    PointCloud2,"/saved_3d_map",qos
)

msg = PointCloud2()
msg.header.frame_id = "saved_map"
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

print("SAVED 3D MAP LOADED: PASS",flush=True)
print("MAP POINTS:",len(p),flush=True)
print("MAP FILE:",path,flush=True)
print("MAP TOPIC: /saved_3d_map",flush=True)

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
