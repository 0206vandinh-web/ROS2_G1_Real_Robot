import os
import sqlite3
import numpy as np
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.qos import ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2

if os.environ.get("ROS_DOMAIN_ID") != "91":
    raise SystemExit("Isolated domain 91 required")

if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
    raise SystemExit("Localhost required")

path = Path(
    "maps/raw_20261215_160648/"
    "raw_20261215_160648_0.db3"
)

db = sqlite3.connect(
    path.resolve().as_uri()+"?mode=ro", uri=True
)

def rows(topic):
    return db.execute("""
        SELECT messages.data FROM messages
        JOIN topics ON messages.topic_id=topics.id
        WHERE topics.name=?
        ORDER BY messages.id
    """,(topic,))

def stamp(m):
    h = m.header.stamp
    return h.sec*1000000000+h.nanosec

def rotate(q,p):
    q = q/np.linalg.norm(q)
    v = q[:3]
    return p+2*np.cross(v,np.cross(v,p)+q[3]*p)

ts, positions, quats = [], [], []

for raw, in rows("/dog_odom"):
    m = deserialize_message(raw,Odometry)
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    pos = np.array([p.x,p.y,p.z])
    a = np.array([q.x,q.y,q.z,q.w])

    if not np.isfinite(pos).all():
        continue
    if not np.isfinite(a).all() or np.linalg.norm(a)<0.5:
        continue
    if ts and stamp(m)<=ts[-1]:
        continue

    ts.append(stamp(m))
    positions.append(pos)
    quats.append(a/np.linalg.norm(a))

ts = np.asarray(ts,dtype=np.int64)
positions = np.asarray(positions)
quats = np.asarray(quats)

if len(ts)<2:
    raise SystemExit("NO VALID ODOM")

ext_t = np.array([-0.007,-0.007,0.472])
ext_q = np.array([0.927,0.374,-0.017,0.007])
ext_q /= np.linalg.norm(ext_q)

clouds = []
used = 0

for k,(raw,) in enumerate(
    rows("/utlidar/cloud_livox_mid360")
):
    if k%2:
        continue

    m = deserialize_message(raw,PointCloud2)
    t = stamp(m)
    i = np.searchsorted(ts,t)

    if i==0 or i>=len(ts):
        continue

    gap = ts[i]-ts[i-1]
    if gap>30000000:
        continue

    a = (t-ts[i-1])/gap
    pos = positions[i-1]*(1-a)+positions[i]*a

    qa,qb = quats[i-1],quats[i].copy()
    if np.dot(qa,qb)<0:
        qb = -qb

    q = qa*(1-a)+qb*a
    q /= np.linalg.norm(q)

    raw_points = point_cloud2.read_points(
        m,field_names=("x","y","z"),skip_nans=True
    )

    if isinstance(raw_points,np.ndarray) and raw_points.dtype.names:
        p = np.column_stack([
            raw_points[n].reshape(-1)
            for n in ("x","y","z")
        ])
    else:
        p = np.asarray(list(raw_points),dtype=float)

    p = p.reshape(-1,3)
    p = p[np.isfinite(p).all(axis=1)][::4]

    r = np.linalg.norm(p,axis=1)
    p = p[(r>=0.3)&(r<=20)]

    xyz = rotate(q,rotate(ext_q,p)+ext_t)+pos
    clouds.append(xyz.astype(np.float32))

    used += 1
    if used%50==0:
        print("3D MAP FRAMES:",used,flush=True)

db.close()

if not clouds:
    raise SystemExit("NO VALID CLOUDS")

p = np.concatenate(clouds,axis=0)

# 5cm voxel downsampling
keys = np.floor(p/0.05).astype(np.int32)
_,idx = np.unique(keys,axis=0,return_index=True)
p = np.ascontiguousarray(p[idx],dtype="<f4")

target = Path("maps/experimental/g1_trial_3d.ply")

with target.open("wb") as f:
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

print("3D MAP FRAMES:",used)
print("3D MAP POINTS:",len(p))
print("3D MAP SAVED:",target,flush=True)

rclpy.init()
node = Node("g1_trial_3d_map")

qos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

pub = node.create_publisher(
    PointCloud2,"/trial/cloud_map",qos
)

msg = PointCloud2()
msg.header.frame_id = "trial_odom"
msg.height = 1
msg.width = len(p)
msg.fields = [
    PointField(name=n,offset=i*4,
               datatype=PointField.FLOAT32,count=1)
    for i,n in enumerate(("x","y","z"))
]
msg.point_step = 12
msg.row_step = len(p)*12
msg.is_bigendian = False
msg.is_dense = True
msg.data = p.tobytes()

pub.publish(msg)
timer = node.create_timer(2.0,lambda: pub.publish(msg))

print("3D MAP PUBLISHING: /trial/cloud_map",flush=True)

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
