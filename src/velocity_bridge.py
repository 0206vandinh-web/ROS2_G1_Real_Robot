#!/usr/bin/env python3
"""ROS2 Twist adapter; default dry run. Real operation requires explicit opt-in and sensor/TF checks.
Not a certified safety controller. Physical stop operator and vendor procedures are mandatory.
"""
import argparse, math, os, subprocess, time, select, sys
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
ROOT=Path(__file__).resolve().parents[1]
class Bridge(Node):
    def __init__(self,args):
        super().__init__('g1_velocity_adapter')
        self.args=args; self.armed=False; self.worker=None; self.last_cmd=0.; self.scan=0.; self.odom=0.; self.cmd=(0.,0.,0.);self.last_log=0.
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.create_subscription(Twist,'/cmd_vel',self.command,10)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_service(SetBool,'/g1/enable_motion',self.enable)
        self.create_timer(.1,self.tick)
        self.get_logger().info('PHYSICAL adapter DISARMED' if args.real else 'DRY RUN: no hardware commands')
    def on_scan(self,m):
        if m.ranges and any(math.isfinite(x) and m.range_min<=x<=m.range_max for x in m.ranges):self.scan=time.monotonic()
    def on_odom(self,m):
        p=m.pose.pose.position
        if m.header.frame_id=='odom' and m.child_frame_id=='base_link' and all(math.isfinite(x) for x in (p.x,p.y,p.z)):self.odom=time.monotonic()
    def command(self,m):
        vals=(m.linear.x,m.linear.y,m.angular.z)
        if not all(map(math.isfinite,vals)):
            self.disarm('invalid velocity');return
        self.cmd=(max(-.10,min(.15,vals[0])),0.,max(-.25,min(.25,vals[2])));self.last_cmd=time.monotonic()
    def healthy(self):
        now=time.monotonic()
        return now-self.scan<.5 and now-self.odom<.5 and self.tf.can_transform('odom','base_link',Time())
    def read_reply(self,prefix,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if not select.select([self.worker.stdout],[],[],max(0,end-time.monotonic()))[0]:break
            line=self.worker.stdout.readline()
            if not line:break
            if line.startswith(prefix):return line.strip()
        raise RuntimeError('SDK worker reply missing')
    def enable(self,req,res):
        if not req.data:self.disarm('operator disable');res.success=True;res.message='disabled';return res
        if not self.args.real:res.success=False;res.message='dry run cannot arm hardware';return res
        if self.armed:res.success=True;res.message='already armed';return res
        if not self.healthy():res.success=False;res.message='real scan/odom/TF not ready';return res
        try:
            env=dict(os.environ);env.pop('CYCLONEDDS_URI',None);env['LD_LIBRARY_PATH']=str(ROOT/'vendor/unitree_sdk2/thirdparty/lib'/os.uname().machine)
            self.worker=subprocess.Popen([str(ROOT/'build/g1_velocity_worker'),self.args.nic,'--physical-test'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1,env=env)
            reply=self.read_reply('G1_READY ',5)
            self.last_cmd=0.; self.armed=True;res.success=True;res.message=reply+'; armed, waiting for fresh command'
        except Exception as e:self.disarm(str(e));res.success=False;res.message=str(e)
        return res
    def disarm(self,reason):
        self.armed=False;self.last_cmd=0.
        if self.worker:
            p=self.worker;self.worker=None
            try:p.stdin.write('QUIT\n');p.stdin.flush();p.wait(timeout=1)
            except Exception:
                p.kill();p.wait()
            if p.stdin:p.stdin.close()
            if p.stdout:p.stdout.close()
        self.get_logger().warning('DISARMED: '+reason)
    def tick(self):
        now=time.monotonic();fresh=now-self.last_cmd<.30
        if not self.args.real:
            if now-self.last_log>=1:
                self.get_logger().info('DRY RUN limited velocity '+str(self.cmd if fresh else (0.,0.,0.)));self.last_log=now
            return
        if not self.armed:return
        if not self.healthy():self.disarm('sensor/TF watchdog');return
        if not fresh:
            if self.last_cmd:self.disarm('cmd_vel watchdog')
            return
        try:
            self.worker.stdin.write(' '.join(map(str,self.cmd))+'\n');self.worker.stdin.flush()
            if self.read_reply('G1_RC ',.5)!='G1_RC 0':raise RuntimeError('SDK rejected velocity')
        except Exception as e:self.disarm(str(e))

def main():
    p=argparse.ArgumentParser();p.add_argument('--real',action='store_true');p.add_argument('--nic');p.add_argument('--confirm-supervised-test',action='store_true');a=p.parse_args()
    if a.real and (not a.confirm_supervised_test or not a.nic or a.nic=='lo' or os.environ.get('G1_REAL_NIC')!=a.nic):p.error('real mode requires matching real NIC and supervised-test flag')
    rclpy.init();n=Bridge(a)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.disarm('shutdown');n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
