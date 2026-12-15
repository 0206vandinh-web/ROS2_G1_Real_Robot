import os
import time
import math
import sqlite3
import numpy as np
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from tf2_ros import StaticTransformBroadcaster

if os.environ.get("ROS_DOMAIN_ID") != "91":
    raise SystemExit("ERROR: isolated domain required")
if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
    raise SystemExit("ERROR: localhost only required")

path = Path(
    "maps/raw_20261215_160648/"
    "raw_20261215_160648_0.db3"
)

db = sqlite3.connect(
    path.resolve().as_uri()+"?mode=ro",
    uri=True
)

def rows(topic):
    return db.execute("""
        SELECT messages.data FROM messages
        JOIN topics ON messages.topic_id=topics.id
        WHERE topics.name=?
        ORDER BY messages.id
    """, (topic,))

def stamp(m):
    h = m.header.stamp
    return h.sec*1000000000+h.nanosec

def rotate(q,p):
    q = q/np.linalg.norm(q)
    v = q[:3]
    return p+2*np.cross(v,np.cross(v,p)+q[3]*p)

ts = []
poses = []
quats = []

for raw, in rows("/dog_odom"):
    m = deserialize_message(raw,Odometry)
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    a = np.array([q.x,q.y,q.z,q.w])

    if not np.isfinite(a).all():
        continue
    if np.linalg.norm(a)<0.5:
        continue
    if ts and stamp(m)<=ts[-1]:
        continue

    ts.append(stamp(m))
    poses.append([p.x,p.y,p.z])
    quats.append(a/np.linalg.norm(a))

ts = np.asarray(ts,dtype=np.int64)
poses = np.asarray(poses)
quats = np.asarray(quats)

if len(ts)<2:
    raise SystemExit("ERROR: no valid odometry")

print("ODOM LOADED:",len(ts),flush=True)

# Candidate transform from previous static TF.
# Experimental only, not calibrated.
ext_t = np.array([-0.007,-0.007,0.472])
ext_q = np.array([0.927,0.374,-0.017,0.007])
ext_q /= np.linalg.norm(ext_q)

rclpy.init()
node = Node("g1_experimental_replay")

pub = node.create_publisher(LaserScan,"/scan",10)
tf_pub = TransformBroadcaster(node)
static_pub = StaticTransformBroadcaster(node)

st = TransformStamped()
st.header.stamp = node.get_clock().now().to_msg()
st.header.frame_id = "trial_base"
st.child_frame_id = "trial_scan"
st.transform.rotation.w = 1.0
static_pub.sendTransform(st)

start = time.monotonic()
while pub.get_subscription_count()==0:
    rclpy.spin_once(node,timeout_sec=0.2)
    if time.monotonic()-start>20:
        raise SystemExit("ERROR: start SLAM in terminal 7")

sent = 0
skipped = 0
previous = None
max_gap = 0.0

try:
    for raw, in rows("/utlidar/cloud_livox_mid360"):
        m = deserialize_message(raw,PointCloud2)
        t = stamp(m)

        if previous is not None:
            max_gap = max(max_gap,(t-previous)/1e9)
        previous = t

        i = np.searchsorted(ts,t)

        if i==0 or i>=len(ts):
            skipped += 1
            continue

        gap = ts[i]-ts[i-1]

        if gap>30000000:
            skipped += 1
            continue

        a = (t-ts[i-1])/gap

        pos = poses[i-1]*(1-a)+poses[i]*a
        qa = quats[i-1]
        qb = quats[i].copy()

        if np.dot(qa,qb)<0:
            qb = -qb

        q = qa*(1-a)+qb*a
        q /= np.linalg.norm(q)

        yaw = math.atan2(
            2*(q[3]*q[2]+q[0]*q[1]),
            1-2*(q[1]**2+q[2]**2)
        )

        raw_points = point_cloud2.read_points(
            m,field_names=("x","y","z"),
            skip_nans=True
        )

        if isinstance(raw_points,np.ndarray) and raw_points.dtype.names:
            p = np.column_stack([
                raw_points[k].reshape(-1)
                for k in ("x","y","z")
            ])
        else:
            p = np.asarray(list(raw_points),dtype=float)

        p = p.reshape(-1,3)
        p = p[np.isfinite(p).all(axis=1)]

        if not len(p):
            skipped += 1
            continue

        # Transform cloud into level coordinates
        # with origin at the candidate lidar position.
        p = rotate(q,rotate(ext_q,p))
        origin = pos+rotate(q,ext_t)

        c,s = math.cos(yaw),math.sin(yaw)
        x = c*p[:,0]+s*p[:,1]
        y = -s*p[:,0]+c*p[:,1]
        r = np.hypot(x,y)

        mask = (
            (np.abs(p[:,2])<=0.45) &
            (r>=0.3) & (r<=20.0)
        )

        ang = np.arctan2(y[mask],x[mask])
        bins = np.floor(
            (ang+np.pi)*360/(2*np.pi)
        ).astype(int)%360

        ranges = np.full(360,np.inf)
        np.minimum.at(ranges,bins,r[mask])

        if np.isfinite(ranges).sum()<50:
            skipped += 1
            continue

        now = node.get_clock().now().to_msg()

        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = "trial_odom"
        tf.child_frame_id = "trial_base"
        tf.transform.translation.x = float(origin[0])
        tf.transform.translation.y = float(origin[1])
        tf.transform.rotation.z = math.sin(yaw/2)
        tf.transform.rotation.w = math.cos(yaw/2)
        tf_pub.sendTransform(tf)

        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = "trial_scan"
        scan.angle_increment = math.pi/180
        scan.angle_min = -math.pi+scan.angle_increment/2
        scan.angle_max = scan.angle_min+359*scan.angle_increment
        scan.range_min = 0.3
        scan.range_max = 20.0
        scan.scan_time = 0.0
        scan.time_increment = 0.0
        scan.ranges = ranges.astype(np.float32).tolist()

        pub.publish(scan)
        sent += 1

        if sent%20==0:
            print("SLAM INPUT:",sent,
                  "SKIPPED:",skipped,flush=True)

        rclpy.spin_once(node,timeout_sec=0.02)
        time.sleep(0.20)

    print("REPLAY FINISHED",flush=True)
    print("Published scans:",sent,flush=True)
    print("Skipped scans:",skipped,flush=True)
    print("Max raw cloud gap:",max_gap,flush=True)

    print("Keep this terminal running for map saving.")

    while rclpy.ok():
        rclpy.spin_once(node,timeout_sec=0.2)

except KeyboardInterrupt:
    pass
finally:
    db.close()
    node.destroy_node()
    rclpy.shutdown()
