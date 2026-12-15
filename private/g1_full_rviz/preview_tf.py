#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

rclpy.init(args=[
    '--ros-args',
    '-r', '/tf_static:=/g1_viz/tf_static'
])

node = Node('g1_unverified_preview_tf')
broadcaster = StaticTransformBroadcaster(node)

def make_tf(parent, child):
    t = TransformStamped()
    t.header.stamp = node.get_clock().now().to_msg()
    t.header.frame_id = parent
    t.child_frame_id = child

    t.transform.translation.x = 0.0
    t.transform.translation.y = 0.0
    t.transform.translation.z = 0.0

    t.transform.rotation.x = 0.0
    t.transform.rotation.y = 0.0
    t.transform.rotation.z = 0.0
    t.transform.rotation.w = 1.0

    return t

broadcaster.sendTransform([
    make_tf('robot_center', 'pelvis'),
    make_tf('mid360_link', 'livox_frame')
])

print('robot_center -> pelvis: PREVIEW', flush=True)
print('mid360_link -> livox_frame: PREVIEW', flush=True)
print('UNVERIFIED EXTRINSICS - NOT FOR SLAM', flush=True)

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
