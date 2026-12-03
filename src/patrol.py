#!/usr/bin/env python3
import argparse,math,time,yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time

def main():
 p=argparse.ArgumentParser();p.add_argument('route');p.add_argument('--confirm-site-validated',action='store_true');a=p.parse_args()
 if not a.confirm_site_validated:raise SystemExit('Validate actual site and route first')
 points=yaml.safe_load(open(a.route))['waypoints']
 if not points or any(len(v)!=3 or not all(math.isfinite(float(x)) for x in v) for v in points):raise SystemExit('Need actual map waypoints [x,y,yaw]')
 rclpy.init();n=Node('g1_real_patrol');client=ActionClient(n,NavigateToPose,'/navigate_to_pose');last={};handle=None
 n.create_subscription(Odometry,'/odom',lambda m:last.update(odom=time.monotonic()),qos_profile_sensor_data)
 n.create_subscription(LaserScan,'/scan',lambda m:last.update(scan=time.monotonic()),qos_profile_sensor_data)
 tf=Buffer();listener=TransformListener(tf,n)
 def ready():return all(time.monotonic()-last.get(k,0)<1 for k in ('scan','odom')) and tf.can_transform('map','base_link',Time())
 try:
  if not client.wait_for_server(timeout_sec=15):raise RuntimeError('No Nav2 action')
  deadline=time.monotonic()+15
  while time.monotonic()<deadline and not ready():rclpy.spin_once(n,timeout_sec=.1)
  if not ready():raise RuntimeError('Missing fresh sensors or map TF')
  for i,(x,y,yaw) in enumerate(points,1):
   if not ready():raise RuntimeError('Sensor or TF unavailable')
   g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=float(x);g.pose.pose.position.y=float(y);g.pose.pose.orientation.z=math.sin(yaw/2);g.pose.pose.orientation.w=math.cos(yaw/2)
   print(f'GOAL {i}/{len(points)} ({x},{y},{yaw})',flush=True)
   f=client.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=10)
   if not f.done() or not f.result().accepted:raise RuntimeError('Rejected or unavailable')
   handle=f.result();r=handle.get_result_async();deadline=time.monotonic()+180
   while not r.done():
    rclpy.spin_once(n,timeout_sec=.1)
    if not ready() or time.monotonic()>deadline:raise RuntimeError('Sensor/TF timeout or goal timeout')
   if r.result().status!=GoalStatus.STATUS_SUCCEEDED:raise RuntimeError('Goal failed')
   handle=None;print(f'ARRIVED {i}/{len(points)}',flush=True)
  print('PASS: route complete');return 0
 except (KeyboardInterrupt,RuntimeError) as e:
  print('STOP:',e)
  if handle and rclpy.ok():rclpy.spin_until_future_complete(n,handle.cancel_goal_async(),timeout_sec=3)
  return 1
 finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':raise SystemExit(main())
