#!/usr/bin/env python3
import argparse,math,time,yaml,os,signal,sys
from pathlib import Path
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import SetBool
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
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Node('g1_real_patrol');client=ActionClient(n,NavigateToPose,'/navigate_to_pose');last={};handle=None;pending=None
 signal.signal(signal.SIGTERM,signal.default_int_handler)
 progress=None; completed=0
 if os.environ.get('G1_PATROL_PROGRESS')=='1':
  try:
   sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'G1_Digital_Twin'))
   from patrol_progress import PatrolProgress
   progress=PatrolProgress(n,real=(os.environ.get('ROS_DOMAIN_ID')=='0' and bool(os.environ.get('G1_REAL_NIC'))))
  except Exception as e:print('Progress telemetry unavailable:',e,flush=True)
 def report(status):
  if progress:
   try:progress.update(points,completed,status)
   except Exception as e:print('Progress telemetry failed:',e,flush=True)
 report('RUNNING')
 disarm_client=n.create_client(SetBool,'/g1/enable_motion') if os.environ.get('G1_REAL_NIC') else None
 def request_disarm():
  if disarm_client is None:return True
  try:
   if not rclpy.ok() or not disarm_client.wait_for_service(timeout_sec=.5):raise RuntimeError('disarm service unavailable')
   f=disarm_client.call_async(SetBool.Request(data=False));rclpy.spin_until_future_complete(n,f,timeout_sec=2.)
   if not f.done() or not f.result().success:raise RuntimeError('disarm not acknowledged')
   return True
  except Exception as e:
   print('WARNING: '+str(e)+'; physical stop required',flush=True);return False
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
   pending=client.send_goal_async(g);deadline=time.monotonic()+10
   while not pending.done():
    rclpy.spin_once(n,timeout_sec=.1)
    if not ready() or time.monotonic()>deadline:raise RuntimeError('Sensor/TF or goal acceptance timeout')
   if not pending.result().accepted:raise RuntimeError('Goal rejected')
   handle=pending.result();pending=None;r=handle.get_result_async();deadline=time.monotonic()+180
   while not r.done():
    rclpy.spin_once(n,timeout_sec=.1)
    if not ready() or time.monotonic()>deadline:raise RuntimeError('Sensor/TF timeout or goal timeout')
   if r.result().status!=GoalStatus.STATUS_SUCCEEDED:raise RuntimeError('Goal failed')
   completed=i;report('RUNNING');handle=None;print(f'ARRIVED {i}/{len(points)}',flush=True)
  if not request_disarm():report('DISARM_UNCONFIRMED');return 1
  report('DONE')
  print('PASS: route complete');return 0
 except (KeyboardInterrupt,Exception) as e:
  print('STOP:',e,flush=True);report('FAILED_OR_CANCELLED');request_disarm()
  try:
   if pending is not None and rclpy.ok():
    rclpy.spin_until_future_complete(n,pending,timeout_sec=3.)
    if not pending.done():raise RuntimeError('goal acceptance remains unknown')
    if pending.result().accepted:handle=pending.result()
   if handle is not None:
    if not rclpy.ok():raise RuntimeError('ROS context unavailable')
    f=handle.cancel_goal_async();rclpy.spin_until_future_complete(n,f,timeout_sec=3.)
    if not f.done() or not f.result().goals_canceling:raise RuntimeError('goal cancellation not acknowledged')
  except Exception as err:print('WARNING: '+str(err)+'; check Nav2 and physical stop',flush=True)
  return 1
 finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':raise SystemExit(main())
