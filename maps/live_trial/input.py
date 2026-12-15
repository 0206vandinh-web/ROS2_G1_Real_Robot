import os
import sys
import time
import math
import json
import subprocess
from collections import deque

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener
from tf2_ros import TransformBroadcaster


def local_output():
    assert os.environ.get("ROS_DOMAIN_ID") == "92"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"

    rclpy.init(args=[])
    node = Node("g1_trial_scan_output")
    pub = node.create_publisher(LaserScan, "/scan", 10)
    tf_pub = TransformBroadcaster(node)

    try:
        for line in sys.stdin:
            a = json.loads(line)
            stamp = node.get_clock().now().to_msg()

            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = "trial_live_odom"
            tf.child_frame_id = "trial_laser_base"
            tf.transform.translation.x = a["x"]
            tf.transform.translation.y = a["y"]
            tf.transform.rotation.z = math.sin(a["yaw"]/2)
            tf.transform.rotation.w = math.cos(a["yaw"]/2)
            tf_pub.sendTransform(tf)

            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = "trial_laser_base"
            scan.angle_increment = math.pi/180
            scan.angle_min = -math.pi+scan.angle_increment/2
            scan.angle_max = scan.angle_min+359*scan.angle_increment
            scan.range_min = 0.3
            scan.range_max = 20.0

            scan.ranges = [
                float("inf") if v is None else v
                for v in a["ranges"]
            ]

            pub.publish(scan)
            rclpy.spin_once(node, timeout_sec=0)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def rotate(q,p):
    a = np.array([q.x,q.y,q.z,q.w])
    a /= np.linalg.norm(a)
    v = a[:3]
    return p+2*np.cross(v,np.cross(v,p)+a[3]*p)


def receiver():
    assert os.environ.get("ROS_DOMAIN_ID") == "0"

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "92"
    env["ROS_LOCALHOST_ONLY"] = "1"
    env.pop("CYCLONEDDS_URI",None)

    child = subprocess.Popen(
        [sys.executable,__file__,"output"],
        stdin=subprocess.PIPE,
        text=True,
        bufsize=1,
        env=env
    )

    rclpy.init(args=[
        "--ros-args",
        "-r","/tf:=/g1_viz/tf",
        "-r","/tf_static:=/g1_viz/tf_static"
    ])

    node = Node("g1_trial_live_input")
    buf = Buffer()
    listener = TransformListener(buf,node)

    queue = deque(maxlen=12)
    last = time.monotonic()
    last_warn = last
    count = 0

    def receive(m):
        queue.append((time.monotonic(),m))

    sub = node.create_subscription(
        PointCloud2,"/g1_viz/cloud",
        receive,qos_profile_sensor_data
    )

    print("LIVE TRIAL MAPPING INPUT STARTED",flush=True)

    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0.02)
            now = time.monotonic()

            if child.poll() is not None:
                raise RuntimeError("Local output exited")

            if now-last>2 and now-last_warn>2:
                print("WARNING: NO VALID SCAN - STOP MOTION TEST",
                      flush=True)
                last_warn = now

            if not queue:
                continue

            received,m = queue[0]

            if now-received>0.7:
                queue.popleft()
                continue

            stamp = Time.from_msg(m.header.stamp)

            try:
                lidar = buf.lookup_transform(
                    "odom",m.header.frame_id,stamp
                )
                base = buf.lookup_transform(
                    "odom","robot_center",stamp
                )
            except Exception:
                continue

            queue.popleft()

            q = base.transform.rotation
            yaw = math.atan2(
                2*(q.w*q.z+q.x*q.y),
                1-2*(q.y*q.y+q.z*q.z)
            )

            raw = point_cloud2.read_points(
                m,field_names=("x","y","z"),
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

            p = rotate(lidar.transform.rotation,p)

            c,s = math.cos(yaw),math.sin(yaw)
            x = c*p[:,0]+s*p[:,1]
            y = -s*p[:,0]+c*p[:,1]
            r = np.hypot(x,y)

            mask = (
                (np.abs(p[:,2])<=0.45) &
                (r>=0.3) &
                (r<=20.0)
            )

            angles = np.arctan2(y[mask],x[mask])
            bins = np.floor(
                (angles+np.pi)*360/(2*np.pi)
            ).astype(int)%360

            ranges = np.full(360,np.inf)
            np.minimum.at(ranges,bins,r[mask])

            valid = np.isfinite(ranges)

            if valid.sum()<50:
                continue

            t = lidar.transform.translation

            packet = {
                "x":float(t.x),
                "y":float(t.y),
                "yaw":yaw,
                "ranges":[
                    float(v) if np.isfinite(v) else None
                    for v in ranges
                ]
            }

            child.stdin.write(json.dumps(packet)+"\n")
            child.stdin.flush()

            last = time.monotonic()
            count += 1

            if count%20==0:
                print("LIVE SCANS:",count,
                      "VALID BINS:",valid.sum(),
                      "XY:",round(t.x,3),round(t.y,3),
                      flush=True)

    except KeyboardInterrupt:
        pass
    finally:
        child.stdin.close()
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.terminate()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    if len(sys.argv)>1 and sys.argv[1]=="output":
        local_output()
    else:
        receiver()
