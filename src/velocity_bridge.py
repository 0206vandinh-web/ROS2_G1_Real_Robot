#!/usr/bin/env python3
"""ROS2 Twist adapter; default dry run. Real operation requires explicit opt-in and sensor/TF checks.
Not a certified safety controller. Physical stop operator and vendor procedures are mandatory.
"""
import argparse, math, os, subprocess, time, select, sys, signal
from rclpy.signals import SignalHandlerOptions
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
from safety_policy import load_policy, scan_reason, odom_reason, tf_reason, MAX_AGE
ROOT=Path(__file__).resolve().parents[1]
class Bridge(Node):
    def __init__(self,args):
        super().__init__('g1_velocity_adapter')
        self.args=args; self.armed=False; self.worker=None; self.last_cmd=0.; self.scan=0.; self.odom=0.; self.cmd=(0.,0.,0.);self.last_log=0.
        self.scan_msg=None;self.odom_msg=None;self.reply_buffer=b""
        self.stop_uncertain=False;self.armed_at=0.
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.create_subscription(Twist,'/cmd_vel',self.command,1)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_service(SetBool,'/g1/enable_motion',self.enable)
        self.create_timer(.1,self.tick)
        self.get_logger().info('PHYSICAL adapter DISARMED' if args.real else 'DRY RUN: no hardware commands')
    def on_scan(self,m):
        self.scan_msg=m;self.scan=time.monotonic()
    def on_odom(self,m):
        self.odom_msg=m;self.odom=time.monotonic()
    def command(self,m):
        vals=(m.linear.x,m.linear.y,m.angular.z)
        if not all(map(math.isfinite,(*vals,m.linear.z,m.angular.x,m.angular.y))):
            self.disarm('invalid velocity');return
        self.cmd=(max(-.10,min(.15,vals[0])),0.,max(-.25,min(.25,vals[2])));self.last_cmd=time.monotonic()
    def health_reason(self):
        now=time.monotonic(); ros_now=self.get_clock().now().nanoseconds*1e-9
        if self.scan_msg is None or now-self.scan>=MAX_AGE:return 'scan receipt timeout'
        if self.odom_msg is None or now-self.odom>=MAX_AGE:return 'odom receipt timeout'
        reason=scan_reason(self.scan_msg,ros_now,self.args.policy) or odom_reason(self.odom_msg,ros_now)
        if reason:return reason
        try:
            t=self.tf.lookup_transform('odom','base_link',Time())
            return tf_reason(t,ros_now)
        except Exception as e:return 'odom TF unavailable: '+str(e)
    def read_reply(self,prefix,seconds):
        end=time.monotonic()+seconds;prefix=prefix.encode()
        while time.monotonic()<end:
            while b'\n' in self.reply_buffer:
                line,self.reply_buffer=self.reply_buffer.split(b'\n',1)
                if line.startswith(prefix):return line.decode(errors='replace').strip()
            if not select.select([self.worker.stdout],[],[],max(0,end-time.monotonic()))[0]:break
            data=os.read(self.worker.stdout.fileno(),4096)
            if not data:break
            self.reply_buffer+=data
            if len(self.reply_buffer)>65536:raise RuntimeError('SDK reply exceeds buffer limit')
        raise RuntimeError('SDK worker reply missing')
    def enable(self,req,res):
        if not req.data:
            res.success=self.disarm('operator disable');res.message='disabled (not physical stop confirmation)' if res.success else 'disabled; SDK stop not confirmed; physical stop required';return res
        if not self.args.real:res.success=False;res.message='dry run cannot arm hardware';return res
        if self.stop_uncertain:res.success=False;res.message='Previous stop uncertain; supervisor review required';return res
        if self.armed:res.success=False;res.message='already armed; disable before new authorization';return res
        reason=self.health_reason()
        if reason:res.success=False;res.message=reason;return res
        try:
            env=dict(os.environ);env.pop('CYCLONEDDS_URI',None);env['LD_LIBRARY_PATH']=str(ROOT/'vendor/unitree_sdk2/thirdparty/lib'/os.uname().machine)
            self.worker=subprocess.Popen([str(ROOT/'build/g1_velocity_worker'),self.args.nic,'--physical-test'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0,env=env,start_new_session=True)
            self.reply_buffer=b""
            reply=self.read_reply('G1_READY ',5)
            reason=self.health_reason()
            if reason:raise RuntimeError('Interlock after SDK startup: '+reason)
            self.last_cmd=0.;self.armed_at=time.monotonic(); self.armed=True;res.success=True;res.message=reply+'; armed, waiting for fresh command'
        except Exception as e:self.disarm(str(e));res.success=False;res.message=str(e)
        return res
    def disarm(self,reason):
        self.armed=False;self.last_cmd=0.;self.cmd=(0.,0.,0.)
        if self.worker:
            p=self.worker;self.worker=None
            try:
                p.stdin.write(b'QUIT\n');p.stdin.flush()
            except (OSError,ValueError):pass
            try:
                rc=p.wait(timeout=1.5)
                if rc!=0:
                    self.stop_uncertain=True
                    print('WARNING: worker exit',rc,'stop not confirmed',file=sys.stderr,flush=True)
            except subprocess.TimeoutExpired:
                self.stop_uncertain=True
                print('WARNING: SDK worker did not exit; physical stop required',file=sys.stderr,flush=True)
                p.kill();p.wait()
            if p.stdin:p.stdin.close()
            if p.stdout:p.stdout.close()
        if rclpy.ok():self.get_logger().warning('DISARMED: '+reason)
        else:print('DISARMED: '+reason,file=sys.stderr,flush=True)
        return not self.stop_uncertain
    def tick(self):
        now=time.monotonic();fresh=now-self.last_cmd<.30
        if not self.args.real:
            if now-self.last_log>=1:
                self.get_logger().info('DRY RUN limited velocity '+str(self.cmd if fresh else (0.,0.,0.)));self.last_log=now
            return
        if not self.armed:return
        if self.worker is None or self.worker.poll() is not None:
            self.stop_uncertain=True;self.disarm('SDK worker exited; stop not confirmed');return
        reason=self.health_reason()
        if reason:self.disarm(reason);return
        if not fresh:
            if self.last_cmd or now-self.armed_at>=.30:self.disarm('cmd_vel watchdog')
            return
        try:
            self.worker.stdin.write((' '.join(map(str,self.cmd))+'\n').encode());self.worker.stdin.flush()
            if self.read_reply('G1_RC ',.5)!='G1_RC 0':raise RuntimeError('SDK rejected velocity')
        except Exception as e:self.disarm(str(e))

def main():
    p=argparse.ArgumentParser();p.add_argument('--real',action='store_true');p.add_argument('--nic');p.add_argument('--confirm-supervised-test',action='store_true');p.add_argument('--safety-config',default=str(ROOT/'config/safety_candidate.json'));a=p.parse_args()
    if a.real and (not a.confirm_supervised_test or not a.nic or a.nic=='lo' or os.environ.get('G1_REAL_NIC')!=a.nic):p.error('real mode requires matching real NIC and supervised-test flag')
    if a.real:
        if os.environ.get('ROS_DOMAIN_ID')!='0' or os.environ.get('ROS_LOCALHOST_ONLY')!='0':p.error('real ROS environment required')
        try:a.policy=load_policy(a.safety_config)
        except (OSError,ValueError) as e:p.error(str(e))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Bridge(a)
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.disarm('shutdown');n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
