import os
import time
from pathlib import Path
from collections import deque

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    qos_profile_sensor_data
)

from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

VOXEL = 0.05
MAX_POINTS = 500000
MAX_RANGE = 20.0

if os.environ.get("ROS_DOMAIN_ID") != "0":
    raise SystemExit("ROS_DOMAIN_ID must be 0")

rclpy.init()

node = Node("g1_live_3d_mapping")

tf_buffer = Buffer()
tf_listener = TransformListener(tf_buffer,node)

queue = deque(maxlen=12)
voxels = {}

qos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

pub = node.create_publisher(
    PointCloud2,
    "/g1_viz/live_3d_map",
    qos
)

target = Path(
    "maps/live_3d/g1_3d_" +
    time.strftime("%Y%m%d_%H%M%S") +
    ".ply"
)

def receive(msg):
    queue.append((time.monotonic(),msg))

sub = node.create_subscription(
    PointCloud2,
    "/g1_viz/cloud",
    receive,
    qos_profile_sensor_data
)

def rotate(q,p):
    a = np.array([q.x,q.y,q.z,q.w])
    norm = np.linalg.norm(a)

    if not np.isfinite(norm) or norm < 0.5:
        raise ValueError("Invalid quaternion")

    a /= norm
    v = a[:3]

    return p + 2*np.cross(
        v,np.cross(v,p)+a[3]*p
    )

def snapshot():
    return np.asarray(
        list(voxels.values()),
        dtype="<f4"
    ).reshape(-1,3)

def publish_map():
    if not voxels:
        return

    header = PointCloud2().header
    header.frame_id = "odom"
    header.stamp = node.get_clock().now().to_msg()

    msg = point_cloud2.create_cloud_xyz32(
        header,snapshot().tolist()
    )

    pub.publish(msg)

def save_map():
    if not voxels:
        return

    p = snapshot()
    tmp = target.with_suffix(".tmp")

    with tmp.open("wb") as f:
        header = (
            "ply\n"
            "format binary_little_endian 1.0\n"
            f"element vertex {len(p)}\n"
            "property float x\n"
            "property float y\n"
            "property float z\n"
            "end_header\n"
        )

        f.write(header.encode())
        f.write(p.tobytes())

    tmp.replace(target)
    print("MAP SAVED:",target,flush=True)

frames = 0
last_input = time.monotonic()
last_process = 0
last_pub = 0
last_save = time.monotonic()
last_log = time.monotonic()
previous_position = None

print("G1 LIVE 3D MAPPING STARTED",flush=True)
print("VOXEL SIZE:",VOXEL,flush=True)
print("MAP TOPIC: /g1_viz/live_3d_map",flush=True)

try:
    while rclpy.ok():

        rclpy.spin_once(node,timeout_sec=0.02)
        now = time.monotonic()

        if now-last_input > 5:
            print(
                "WAITING FOR VALID CLOUD / TF",
                flush=True
            )

            if frames > 0:
                print(
                    "DATA INTERRUPTED: END SESSION",
                    flush=True
                )
                break

            last_input = now

        if not queue:
            continue

        received,m = queue[0]

        if now-received > 0.7:
            queue.popleft()
            continue

        if now-last_process < 0.20:
            queue.popleft()
            continue

        stamp = Time.from_msg(m.header.stamp)

        if stamp.nanoseconds == 0:
            queue.popleft()
            continue

        try:
            tf = tf_buffer.lookup_transform(
                "odom",
                m.header.frame_id,
                stamp
            )
        except Exception:
            continue

        queue.popleft()

        t = tf.transform.translation
        pos = np.array([t.x,t.y,t.z])

        if not np.isfinite(pos).all():
            continue

        if previous_position is not None:
            jump = np.linalg.norm(
                pos-previous_position
            )
            if jump > 0.8:
                print(
                    "POSE JUMP: END SESSION",
                    flush=True
                )
                break

        raw = point_cloud2.read_points(
            m,
            field_names=("x","y","z"),
            skip_nans=True
        )

        if isinstance(raw,np.ndarray) and raw.dtype.names:
            p = np.column_stack([
                raw[k].reshape(-1)
                for k in ("x","y","z")
            ])
        else:
            p = np.asarray(list(raw),dtype=float)

        p = p.reshape(-1,3)
        p = p[np.isfinite(p).all(axis=1)]

        r = np.linalg.norm(p,axis=1)
        p = p[(r>=0.35)&(r<=MAX_RANGE)]

        if len(p)<100:
            continue

        try:
            xyz = rotate(
                tf.transform.rotation,p
            )+pos
        except ValueError:
            continue

        keys = np.floor(
            xyz/VOXEL
        ).astype(np.int32)

        unique,idx = np.unique(
            keys,axis=0,return_index=True
        )

        for k,v in zip(unique,xyz[idx]):
            key = tuple(k)

            if key not in voxels:
                if len(voxels)>=MAX_POINTS:
                    break

                voxels[key] = tuple(v)

        frames += 1
        previous_position = pos
        last_process = now
        last_input = now

        if now-last_pub >= 2.0:
            publish_map()
            last_pub = now

        if now-last_log >= 3.0:
            print(
                "FRAMES:",frames,
                "MAP POINTS:",len(voxels),
                "LIDAR XYZ:",np.round(pos,3),
                flush=True
            )
            last_log = now

        if now-last_save >= 20.0:
            save_map()
            last_save = now

        if len(voxels)>=MAX_POINTS:
            print("MAP POINT LIMIT REACHED",flush=True)
            publish_map()
            break

except KeyboardInterrupt:
    pass

finally:
    save_map()
    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()

    print("3D MAPPING STOPPED",flush=True)
