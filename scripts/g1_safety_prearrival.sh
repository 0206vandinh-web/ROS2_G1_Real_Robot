#!/usr/bin/env bash
# Apply the original G1 pre-arrival safety patch, without starting ROS or hardware.
set -euo pipefail
ROOT="${1:-$HOME/A3/G1_Real_Robot}"
cd "$ROOT"
[[ -f src/velocity_bridge.py && -f scripts/g1_preflight.sh ]] || { echo "Not the expected G1 project: $ROOT" >&2; exit 2; }
PATCH=$(mktemp)
trap 'rm -f "$PATCH"' EXIT
cat > "$PATCH" <<'G1_EMBEDDED_SAFETY_PATCH_EOF'
--- /dev/null
+++ b/src/safety_policy.py
@@ -0,0 +1,82 @@
+"""Conservative candidate software interlock; not a safety-rated controller.
+All real sensor coordinates/coverage and stopping margins need site validation.
+"""
+import json
+import math
+
+MAX_AGE = 0.5  # existing project watchdog, candidate only
+FUTURE_TOL = 0.05
+
+
+def finite(*values):
+    return all(math.isfinite(v) for v in values)
+
+
+def stamp_seconds(stamp):
+    return stamp.sec + stamp.nanosec * 1e-9
+
+
+def fresh(stamp, now):
+    t = stamp_seconds(stamp)
+    return finite(t, now) and t > 0 and -FUTURE_TOL <= now - t <= MAX_AGE
+
+
+def quaternion_ok(q):
+    return finite(q.x, q.y, q.z, q.w) and abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1.) <= .02
+
+
+def xyz_ok(p):
+    return finite(p.x,p.y,p.z)
+
+
+def load_policy(path):
+    with open(path, encoding='utf-8') as f:
+        d=json.load(f)
+    if not isinstance(d,dict) or d.get('site_validated') is not True:
+        raise ValueError('Safety policy locked: actual hardware/site not validated')
+    r=d.get('stop_radius_m')
+    if type(r) not in (int,float) or not math.isfinite(r) or r<=0:
+        raise ValueError('Measured stop radius required')
+    if type(d.get('positive_inf_means_clear')) is not bool:
+        raise ValueError('Explicit scan no-return semantics required')
+    return d
+
+
+def scan_reason(m, now, policy):
+    if m.header.frame_id != 'base_link' or not fresh(m.header.stamp,now):
+        return 'scan frame or timestamp invalid'
+    a,b,step,lo,hi=m.angle_min,m.angle_max,m.angle_increment,m.range_min,m.range_max
+    r=policy['stop_radius_m']
+    if not finite(a,b,step,lo,hi) or not 0<step<=math.pi/4 or not 0<=lo<r<=hi:
+        return 'scan angular/range metadata invalid'
+    count=len(m.ranges)
+    if count<8 or abs((b-a)-(count-1)*step)>max(1e-5,step*.1) or count*step<2*math.pi-1e-4 or count*step>2*math.pi+step+1e-4:
+        return 'scan lacks full-circle coverage or consistent angles'
+    seen=False
+    for v in m.ranges:
+        if v==math.inf and policy['positive_inf_means_clear']:
+            continue
+        if not math.isfinite(v) or not lo<=v<=hi:
+            return 'scan unknown or out-of-range beam'
+        seen=True
+        if v<=r:
+            return 'obstacle inside candidate stop radius'
+    return None if seen else 'scan has no finite returns'
+
+
+def odom_reason(m, now):
+    if m.header.frame_id!='odom' or m.child_frame_id!='base_link' or not fresh(m.header.stamp,now):
+        return 'odom frame or timestamp invalid'
+    p,q=m.pose.pose.position,m.pose.pose.orientation
+    v,w=m.twist.twist.linear,m.twist.twist.angular
+    if not (xyz_ok(p) and quaternion_ok(q) and xyz_ok(v) and xyz_ok(w)):
+        return 'odom pose/twist invalid'
+    return None
+
+
+def tf_reason(t, now):
+    if t.header.frame_id!='odom' or t.child_frame_id!='base_link' or not fresh(t.header.stamp,now):
+        return 'odom TF frame or timestamp invalid'
+    if not (xyz_ok(t.transform.translation) and quaternion_ok(t.transform.rotation)):
+        return 'odom TF values invalid'
+    return None
--- /dev/null
+++ b/config/safety_candidate.json
@@ -0,0 +1,6 @@
+{
+  "site_validated": false,
+  "stop_radius_m": null,
+  "positive_inf_means_clear": null,
+  "notes": "LOCKED candidate. Require vendor-supervised real hardware review, a base_link-centered full-circle scan, verified no-return semantics, body swept envelope and measured stopping margin before any motion. Not a safety-rated system."
+}
--- /dev/null
+++ b/config/hardware_inventory_candidate.json
@@ -0,0 +1,8 @@
+{
+  "robot": {"edition": null, "firmware": null, "mode_machine": null, "urdf": null, "hand_type": null, "sdk_permission_confirmed": false},
+  "network": {"nic": null, "host_ip": null, "robot_ip": null},
+  "lidar": {"model": null, "ip": null, "cloud_topic": null, "scan_topic": null, "frame": null, "extrinsics_validated": false, "coverage_validated": false},
+  "camera": {"model": null, "topics": null},
+  "localization": {"odom_source": null, "tf_validated": false},
+  "acceptance": {"physical_stop_tested": false, "communication_loss_tested": false, "stopping_distance_measured": false, "motion_approved": false}
+}
--- a/src/velocity_bridge.py
+++ b/src/velocity_bridge.py
@@ -2,7 +2,8 @@
 """ROS2 Twist adapter; default dry run. Real operation requires explicit opt-in and sensor/TF checks.
 Not a certified safety controller. Physical stop operator and vendor procedures are mandatory.
 """
-import argparse, math, os, subprocess, time, select, sys
+import argparse, math, os, subprocess, time, select, sys, signal
+from rclpy.signals import SignalHandlerOptions
 from pathlib import Path
 import rclpy
 from rclpy.node import Node
@@ -13,61 +14,91 @@
 from nav_msgs.msg import Odometry
 from std_srvs.srv import SetBool
 from tf2_ros import Buffer, TransformListener
+from safety_policy import load_policy, scan_reason, odom_reason, tf_reason, MAX_AGE
 ROOT=Path(__file__).resolve().parents[1]
 class Bridge(Node):
     def __init__(self,args):
         super().__init__('g1_velocity_adapter')
         self.args=args; self.armed=False; self.worker=None; self.last_cmd=0.; self.scan=0.; self.odom=0.; self.cmd=(0.,0.,0.);self.last_log=0.
+        self.scan_msg=None;self.odom_msg=None;self.reply_buffer=b""
+        self.stop_uncertain=False;self.armed_at=0.
         self.tf=Buffer();self.listener=TransformListener(self.tf,self)
-        self.create_subscription(Twist,'/cmd_vel',self.command,10)
+        self.create_subscription(Twist,'/cmd_vel',self.command,1)
         self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
         self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
         self.create_service(SetBool,'/g1/enable_motion',self.enable)
         self.create_timer(.1,self.tick)
         self.get_logger().info('PHYSICAL adapter DISARMED' if args.real else 'DRY RUN: no hardware commands')
     def on_scan(self,m):
-        if m.ranges and any(math.isfinite(x) and m.range_min<=x<=m.range_max for x in m.ranges):self.scan=time.monotonic()
+        self.scan_msg=m;self.scan=time.monotonic()
     def on_odom(self,m):
-        p=m.pose.pose.position
-        if m.header.frame_id=='odom' and m.child_frame_id=='base_link' and all(math.isfinite(x) for x in (p.x,p.y,p.z)):self.odom=time.monotonic()
+        self.odom_msg=m;self.odom=time.monotonic()
     def command(self,m):
         vals=(m.linear.x,m.linear.y,m.angular.z)
-        if not all(map(math.isfinite,vals)):
+        if not all(map(math.isfinite,(*vals,m.linear.z,m.angular.x,m.angular.y))):
             self.disarm('invalid velocity');return
         self.cmd=(max(-.10,min(.15,vals[0])),0.,max(-.25,min(.25,vals[2])));self.last_cmd=time.monotonic()
-    def healthy(self):
-        now=time.monotonic()
-        return now-self.scan<.5 and now-self.odom<.5 and self.tf.can_transform('odom','base_link',Time())
+    def health_reason(self):
+        now=time.monotonic(); ros_now=self.get_clock().now().nanoseconds*1e-9
+        if self.scan_msg is None or now-self.scan>=MAX_AGE:return 'scan receipt timeout'
+        if self.odom_msg is None or now-self.odom>=MAX_AGE:return 'odom receipt timeout'
+        reason=scan_reason(self.scan_msg,ros_now,self.args.policy) or odom_reason(self.odom_msg,ros_now)
+        if reason:return reason
+        try:
+            t=self.tf.lookup_transform('odom','base_link',Time())
+            return tf_reason(t,ros_now)
+        except Exception as e:return 'odom TF unavailable: '+str(e)
     def read_reply(self,prefix,seconds):
-        end=time.monotonic()+seconds
+        end=time.monotonic()+seconds;prefix=prefix.encode()
         while time.monotonic()<end:
+            while b'\n' in self.reply_buffer:
+                line,self.reply_buffer=self.reply_buffer.split(b'\n',1)
+                if line.startswith(prefix):return line.decode(errors='replace').strip()
             if not select.select([self.worker.stdout],[],[],max(0,end-time.monotonic()))[0]:break
-            line=self.worker.stdout.readline()
-            if not line:break
-            if line.startswith(prefix):return line.strip()
+            data=os.read(self.worker.stdout.fileno(),4096)
+            if not data:break
+            self.reply_buffer+=data
+            if len(self.reply_buffer)>65536:raise RuntimeError('SDK reply exceeds buffer limit')
         raise RuntimeError('SDK worker reply missing')
     def enable(self,req,res):
-        if not req.data:self.disarm('operator disable');res.success=True;res.message='disabled';return res
+        if not req.data:
+            res.success=self.disarm('operator disable');res.message='disabled (not physical stop confirmation)' if res.success else 'disabled; SDK stop not confirmed; physical stop required';return res
         if not self.args.real:res.success=False;res.message='dry run cannot arm hardware';return res
-        if self.armed:res.success=True;res.message='already armed';return res
-        if not self.healthy():res.success=False;res.message='real scan/odom/TF not ready';return res
+        if self.stop_uncertain:res.success=False;res.message='Previous stop uncertain; supervisor review required';return res
+        if self.armed:res.success=False;res.message='already armed; disable before new authorization';return res
+        reason=self.health_reason()
+        if reason:res.success=False;res.message=reason;return res
         try:
             env=dict(os.environ);env.pop('CYCLONEDDS_URI',None);env['LD_LIBRARY_PATH']=str(ROOT/'vendor/unitree_sdk2/thirdparty/lib'/os.uname().machine)
-            self.worker=subprocess.Popen([str(ROOT/'build/g1_velocity_worker'),self.args.nic,'--physical-test'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1,env=env)
+            self.worker=subprocess.Popen([str(ROOT/'build/g1_velocity_worker'),self.args.nic,'--physical-test'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0,env=env,start_new_session=True)
+            self.reply_buffer=b""
             reply=self.read_reply('G1_READY ',5)
-            self.last_cmd=0.; self.armed=True;res.success=True;res.message=reply+'; armed, waiting for fresh command'
+            reason=self.health_reason()
+            if reason:raise RuntimeError('Interlock after SDK startup: '+reason)
+            self.last_cmd=0.;self.armed_at=time.monotonic(); self.armed=True;res.success=True;res.message=reply+'; armed, waiting for fresh command'
         except Exception as e:self.disarm(str(e));res.success=False;res.message=str(e)
         return res
     def disarm(self,reason):
-        self.armed=False;self.last_cmd=0.
+        self.armed=False;self.last_cmd=0.;self.cmd=(0.,0.,0.)
         if self.worker:
             p=self.worker;self.worker=None
-            try:p.stdin.write('QUIT\n');p.stdin.flush();p.wait(timeout=1)
-            except Exception:
+            try:
+                p.stdin.write(b'QUIT\n');p.stdin.flush()
+            except (OSError,ValueError):pass
+            try:
+                rc=p.wait(timeout=1.5)
+                if rc!=0:
+                    self.stop_uncertain=True
+                    print('WARNING: worker exit',rc,'stop not confirmed',file=sys.stderr,flush=True)
+            except subprocess.TimeoutExpired:
+                self.stop_uncertain=True
+                print('WARNING: SDK worker did not exit; physical stop required',file=sys.stderr,flush=True)
                 p.kill();p.wait()
             if p.stdin:p.stdin.close()
             if p.stdout:p.stdout.close()
-        self.get_logger().warning('DISARMED: '+reason)
+        if rclpy.ok():self.get_logger().warning('DISARMED: '+reason)
+        else:print('DISARMED: '+reason,file=sys.stderr,flush=True)
+        return not self.stop_uncertain
     def tick(self):
         now=time.monotonic();fresh=now-self.last_cmd<.30
         if not self.args.real:
@@ -75,19 +106,27 @@
                 self.get_logger().info('DRY RUN limited velocity '+str(self.cmd if fresh else (0.,0.,0.)));self.last_log=now
             return
         if not self.armed:return
-        if not self.healthy():self.disarm('sensor/TF watchdog');return
+        if self.worker is None or self.worker.poll() is not None:
+            self.stop_uncertain=True;self.disarm('SDK worker exited; stop not confirmed');return
+        reason=self.health_reason()
+        if reason:self.disarm(reason);return
         if not fresh:
-            if self.last_cmd:self.disarm('cmd_vel watchdog')
+            if self.last_cmd or now-self.armed_at>=.30:self.disarm('cmd_vel watchdog')
             return
         try:
-            self.worker.stdin.write(' '.join(map(str,self.cmd))+'\n');self.worker.stdin.flush()
+            self.worker.stdin.write((' '.join(map(str,self.cmd))+'\n').encode());self.worker.stdin.flush()
             if self.read_reply('G1_RC ',.5)!='G1_RC 0':raise RuntimeError('SDK rejected velocity')
         except Exception as e:self.disarm(str(e))
 
 def main():
-    p=argparse.ArgumentParser();p.add_argument('--real',action='store_true');p.add_argument('--nic');p.add_argument('--confirm-supervised-test',action='store_true');a=p.parse_args()
+    p=argparse.ArgumentParser();p.add_argument('--real',action='store_true');p.add_argument('--nic');p.add_argument('--confirm-supervised-test',action='store_true');p.add_argument('--safety-config',default=str(ROOT/'config/safety_candidate.json'));a=p.parse_args()
     if a.real and (not a.confirm_supervised_test or not a.nic or a.nic=='lo' or os.environ.get('G1_REAL_NIC')!=a.nic):p.error('real mode requires matching real NIC and supervised-test flag')
-    rclpy.init();n=Bridge(a)
+    if a.real:
+        if os.environ.get('ROS_DOMAIN_ID')!='0' or os.environ.get('ROS_LOCALHOST_ONLY')!='0':p.error('real ROS environment required')
+        try:a.policy=load_policy(a.safety_config)
+        except (OSError,ValueError) as e:p.error(str(e))
+    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Bridge(a)
+    signal.signal(signal.SIGTERM,signal.default_int_handler)
     try:rclpy.spin(n)
     except KeyboardInterrupt:pass
     finally:n.disarm('shutdown');n.destroy_node();rclpy.try_shutdown()
--- a/src/velocity_worker.cpp
+++ b/src/velocity_worker.cpp
@@ -6,6 +6,21 @@
 #include <iostream>
 #include <sstream>
 #include <string>
+// Stop is a best-effort SDK request, not an emergency stop or proof of rest.
+struct StopGuard {
+ unitree::robot::g1::LocoClient& client;
+ bool moved=false;
+ int finish() noexcept {
+  if(!moved)return 0;
+  moved=false;
+  try {
+   int rc=client.StopMove();
+   if(rc!=0)std::cerr<<"STOP request failed rc="<<rc<<std::endl;
+   return rc;
+  }catch(...){std::cerr<<"STOP request threw; physical stop required"<<std::endl;return -1;}
+ }
+ ~StopGuard(){finish();}
+};
 int main(int argc,char** argv){
  if(argc!=3 || std::string(argv[2])!="--physical-test"){std::cerr<<"Explicit physical test flag required\n";return 2;}
  try{
@@ -13,18 +28,19 @@
  unitree::robot::g1::LocoClient client; client.Init();client.SetTimeout(0.5f);
  int fsm=-1; if(client.GetFsmId(fsm)!=0){std::cerr<<"FSM query failed\n";return 1;}
  std::cout<<"G1_READY "<<fsm<<std::endl;
- std::string line; bool moved=false; int rc=0;
+ StopGuard guard{client};
+ std::string line; int rc=0;
  while(std::getline(std::cin,line)){
   if(line=="QUIT")break;
   std::istringstream is(line); float x,y,w;std::string extra;
   if(!(is>>x>>y>>w)||is>>extra||!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(w)){rc=-1;break;}
   x=std::clamp(x,-0.10f,0.15f);y=0.f;w=std::clamp(w,-0.25f,0.25f);
-  moved=true;
+  guard.moved=true;
   rc=client.SetVelocity(x,y,w,0.30f);
   std::cout<<"G1_RC "<<rc<<std::endl;
   if(rc!=0)break;
  }
- if(moved)client.StopMove();
- return rc==0?0:1;
+ int stop_rc=guard.finish();
+ return rc==0 && stop_rc==0?0:1;
  }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
 }
--- a/src/patrol.py
+++ b/src/patrol.py
@@ -1,5 +1,7 @@
 #!/usr/bin/env python3
-import argparse,math,time,yaml
+import argparse,math,time,yaml,os,signal
+from rclpy.signals import SignalHandlerOptions
+from std_srvs.srv import SetBool
 import rclpy
 from rclpy.node import Node
 from rclpy.action import ActionClient
@@ -16,7 +18,18 @@
  if not a.confirm_site_validated:raise SystemExit('Validate actual site and route first')
  points=yaml.safe_load(open(a.route))['waypoints']
  if not points or any(len(v)!=3 or not all(math.isfinite(float(x)) for x in v) for v in points):raise SystemExit('Need actual map waypoints [x,y,yaw]')
- rclpy.init();n=Node('g1_real_patrol');client=ActionClient(n,NavigateToPose,'/navigate_to_pose');last={};handle=None
+ rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Node('g1_real_patrol');client=ActionClient(n,NavigateToPose,'/navigate_to_pose');last={};handle=None;pending=None
+ signal.signal(signal.SIGTERM,signal.default_int_handler)
+ disarm_client=n.create_client(SetBool,'/g1/enable_motion') if os.environ.get('G1_REAL_NIC') else None
+ def request_disarm():
+  if disarm_client is None:return True
+  try:
+   if not rclpy.ok() or not disarm_client.wait_for_service(timeout_sec=.5):raise RuntimeError('disarm service unavailable')
+   f=disarm_client.call_async(SetBool.Request(data=False));rclpy.spin_until_future_complete(n,f,timeout_sec=2.)
+   if not f.done() or not f.result().success:raise RuntimeError('disarm not acknowledged')
+   return True
+  except Exception as e:
+   print('WARNING: '+str(e)+'; physical stop required',flush=True);return False
  n.create_subscription(Odometry,'/odom',lambda m:last.update(odom=time.monotonic()),qos_profile_sensor_data)
  n.create_subscription(LaserScan,'/scan',lambda m:last.update(scan=time.monotonic()),qos_profile_sensor_data)
  tf=Buffer();listener=TransformListener(tf,n)
@@ -30,18 +43,31 @@
    if not ready():raise RuntimeError('Sensor or TF unavailable')
    g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=float(x);g.pose.pose.position.y=float(y);g.pose.pose.orientation.z=math.sin(yaw/2);g.pose.pose.orientation.w=math.cos(yaw/2)
    print(f'GOAL {i}/{len(points)} ({x},{y},{yaw})',flush=True)
-   f=client.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=10)
-   if not f.done() or not f.result().accepted:raise RuntimeError('Rejected or unavailable')
-   handle=f.result();r=handle.get_result_async();deadline=time.monotonic()+180
+   pending=client.send_goal_async(g);deadline=time.monotonic()+10
+   while not pending.done():
+    rclpy.spin_once(n,timeout_sec=.1)
+    if not ready() or time.monotonic()>deadline:raise RuntimeError('Sensor/TF or goal acceptance timeout')
+   if not pending.result().accepted:raise RuntimeError('Goal rejected')
+   handle=pending.result();pending=None;r=handle.get_result_async();deadline=time.monotonic()+180
    while not r.done():
     rclpy.spin_once(n,timeout_sec=.1)
     if not ready() or time.monotonic()>deadline:raise RuntimeError('Sensor/TF timeout or goal timeout')
    if r.result().status!=GoalStatus.STATUS_SUCCEEDED:raise RuntimeError('Goal failed')
    handle=None;print(f'ARRIVED {i}/{len(points)}',flush=True)
+  if not request_disarm():return 1
   print('PASS: route complete');return 0
- except (KeyboardInterrupt,RuntimeError) as e:
-  print('STOP:',e)
-  if handle and rclpy.ok():rclpy.spin_until_future_complete(n,handle.cancel_goal_async(),timeout_sec=3)
+ except (KeyboardInterrupt,Exception) as e:
+  print('STOP:',e,flush=True);request_disarm()
+  try:
+   if pending is not None and rclpy.ok():
+    rclpy.spin_until_future_complete(n,pending,timeout_sec=3.)
+    if not pending.done():raise RuntimeError('goal acceptance remains unknown')
+    if pending.result().accepted:handle=pending.result()
+   if handle is not None:
+    if not rclpy.ok():raise RuntimeError('ROS context unavailable')
+    f=handle.cancel_goal_async();rclpy.spin_until_future_complete(n,f,timeout_sec=3.)
+    if not f.done() or not f.result().goals_canceling:raise RuntimeError('goal cancellation not acknowledged')
+  except Exception as err:print('WARNING: '+str(err)+'; check Nav2 and physical stop',flush=True)
   return 1
  finally:n.destroy_node();rclpy.try_shutdown()
 if __name__=='__main__':raise SystemExit(main())
--- a/scripts/run_nav.sh
+++ b/scripts/run_nav.sh
@@ -4,4 +4,5 @@
 [[ -n ${G1_REAL_NIC:-} ]] || { echo 'Source scripts/env.sh real NIC first'; exit 1; }
 MAP=${1:?Specify actual map yaml}; PARAMS=${2:?Specify validated real Nav2 params yaml}
 [[ -f "$MAP" && -f "$PARAMS" ]] || exit 2
-exec ros2 launch nav2_bringup bringup_launch.py use_sim_time:=False slam:=False autostart:=True use_composition:=False map:="$(realpath "$MAP")" params_file:="$(realpath "$PARAMS")"
+echo "Nav2 starts INACTIVE; do not activate until supervised hardware acceptance."
+exec ros2 launch nav2_bringup bringup_launch.py use_sim_time:=False slam:=False autostart:=False use_composition:=False map:="$(realpath "$MAP")" params_file:="$(realpath "$PARAMS")"
--- a/scripts/g1_preflight.sh
+++ b/scripts/g1_preflight.sh
@@ -34,12 +34,16 @@
 ip -br addr > "$PREFLIGHT_DIR/network.txt"
 ip route >> "$PREFLIGHT_DIR/network.txt"
 if command -v wslinfo >/dev/null; then wslinfo --networking-mode >> "$PREFLIGHT_DIR/network.txt" 2>&1 || true; fi
-BACKUP="$PREFLIGHT_DIR/project_source_backup.tar.gz"
-tar --exclude='__pycache__' -czf "$BACKUP" README.md .gitignore CMakeLists.txt src scripts config
-if [[ -d '/mnt/d/A VAM' ]]; then
-  DEST="/mnt/d/A VAM/G1_Preflight_Backup/$STAMP"
-  if mkdir -p "$DEST" && cp "$BACKUP" "$PREFLIGHT_DIR/versions.txt" "$DEST/"; then echo "Source backup: $DEST"; else echo 'WARNING: D drive backup copy failed; local archive retained'; fi
-else echo 'WARNING: D drive not mounted; local archive retained'; fi
+if [[ ${G1_PREFLIGHT_NO_BACKUP:-0} == 1 ]]; then
+  echo 'Source backup skipped by operator; test logs retained.'
+else
+  BACKUP="$PREFLIGHT_DIR/project_source_backup.tar.gz"
+  tar --exclude='__pycache__' -czf "$BACKUP" README.md .gitignore CMakeLists.txt src scripts config
+  if [[ -d '/mnt/d/A VAM' ]]; then
+    DEST="/mnt/d/A VAM/G1_Preflight_Backup/$STAMP"
+    if mkdir -p "$DEST" && cp "$BACKUP" "$PREFLIGHT_DIR/versions.txt" "$DEST/"; then echo "Source backup: $DEST"; else echo 'WARNING: D drive backup copy failed; local archive retained'; fi
+  else echo 'WARNING: D drive not mounted; local archive retained'; fi
+fi
 /usr/bin/python3 - <<'PY' 2>&1 | tee "$PREFLIGHT_DIR/report.txt"
 import os, sys, time, math, signal, subprocess, ast, json, re, struct, shutil
 from pathlib import Path
--- /dev/null
+++ b/tests/test_safety_policy.py
@@ -0,0 +1,63 @@
+#!/usr/bin/env python3
+"""Synthetic unit tests only; no ROS, hardware, SDK or real calibration."""
+import json, math, sys, tempfile, unittest
+from pathlib import Path
+from types import SimpleNamespace as N
+sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
+from safety_policy import fresh, load_policy, scan_reason, odom_reason, tf_reason
+
+NOW=100.
+POLICY={'stop_radius_m':.8,'positive_inf_means_clear':False}  # synthetic only
+
+def stamp(t=NOW):
+    return N(sec=int(t),nanosec=round((t-int(t))*1e9))
+def header(frame,t=NOW):return N(frame_id=frame,stamp=stamp(t))
+def vec():return N(x=0.,y=0.,z=0.)
+def quat():return N(x=0.,y=0.,z=0.,w=1.)
+def scan():return N(header=header('base_link'),angle_min=-math.pi,angle_max=math.pi-math.pi/8,angle_increment=math.pi/8,range_min=.1,range_max=5.,ranges=[2.]*16)
+def odom():return N(header=header('odom'),child_frame_id='base_link',pose=N(pose=N(position=vec(),orientation=quat())),twist=N(twist=N(linear=vec(),angular=vec())))
+def tf():return N(header=header('odom'),child_frame_id='base_link',transform=N(translation=vec(),rotation=quat()))
+
+class Safety(unittest.TestCase):
+    def test_default_lock(self):
+        with self.assertRaises(ValueError):load_policy(Path(__file__).resolve().parents[1]/'config/safety_candidate.json')
+    def test_incomplete_policy(self):
+        with tempfile.TemporaryDirectory() as d:
+            p=Path(d)/'p.json';p.write_text(json.dumps({'site_validated':True,'stop_radius_m':None,'positive_inf_means_clear':False}))
+            with self.assertRaises(ValueError):load_policy(p)
+    def test_stamp(self):
+        for t in (0.,99.49,100.06):self.assertFalse(fresh(stamp(t),NOW))
+        self.assertTrue(fresh(stamp(99.6),NOW))
+    def test_scan_clear(self):self.assertIsNone(scan_reason(scan(),NOW,POLICY))
+    def test_obstacle_each_direction(self):
+        for i in range(16):
+            m=scan();m.ranges[i]=.8;self.assertIsNotNone(scan_reason(m,NOW,POLICY))
+    def test_scan_stale(self):
+        m=scan();m.header.stamp=stamp(98);self.assertIsNotNone(scan_reason(m,NOW,POLICY))
+    def test_scan_frame(self):
+        m=scan();m.header.frame_id='lidar';self.assertIsNotNone(scan_reason(m,NOW,POLICY))
+    def test_scan_partial(self):
+        m=scan();m.ranges=m.ranges[:8];m.angle_max=m.angle_min+7*m.angle_increment;self.assertIsNotNone(scan_reason(m,NOW,POLICY))
+    def test_scan_bad_metadata(self):
+        m=scan();m.angle_max=math.nan;self.assertIsNotNone(scan_reason(m,NOW,POLICY))
+    def test_scan_bad_ranges(self):
+        for v in (math.nan,-math.inf,math.inf,.01,6.):
+            m=scan();m.ranges[0]=v;self.assertIsNotNone(scan_reason(m,NOW,POLICY))
+    def test_scan_no_return(self):
+        m=scan();m.ranges[0]=math.inf;p=dict(POLICY,positive_inf_means_clear=True);self.assertIsNone(scan_reason(m,NOW,p));m.ranges=[math.inf]*16;self.assertIsNotNone(scan_reason(m,NOW,p))
+    def test_odom_clear(self):self.assertIsNone(odom_reason(odom(),NOW))
+    def test_odom_stale(self):
+        m=odom();m.header.stamp=stamp(90.);self.assertIsNotNone(odom_reason(m,NOW))
+    def test_odom_invalid_pose(self):
+        m=odom();m.pose.pose.orientation.w=0.;self.assertIsNotNone(odom_reason(m,NOW))
+    def test_odom_invalid_twist(self):
+        m=odom();m.twist.twist.linear.x=math.nan;self.assertIsNotNone(odom_reason(m,NOW))
+    def test_odom_frame(self):
+        m=odom();m.child_frame_id='pelvis';self.assertIsNotNone(odom_reason(m,NOW))
+    def test_tf_clear(self):self.assertIsNone(tf_reason(tf(),NOW))
+    def test_tf_stale(self):
+        m=tf();m.header.stamp=stamp(99.);self.assertIsNotNone(tf_reason(m,NOW))
+    def test_tf_invalid(self):
+        m=tf();m.transform.translation.x=math.inf;self.assertIsNotNone(tf_reason(m,NOW))
+
+if __name__=='__main__':unittest.main(verbosity=2)
--- /dev/null
+++ b/SAFETY_PREARRIVAL.md
@@ -0,0 +1,10 @@
+# G1 safety candidate — pre-arrival only
+
+The existing 8/8 preflight results are for the old software baseline. After this patch, run the pure Python safety tests, rebuild only g1_velocity_worker, then rerun the isolated dry-run preflight. Do not connect the robot for these tests.
+
+* `config/safety_candidate.json` is intentionally locked (site_validated=false). The bridge refuses real-mode startup until actual hardware/site review and a measured stop radius with explicit scan no-return semantics are supplied. The preview URDF and synthetic tests do not establish these values.
+* The candidate interlock requires a full-circle, base_link-centered scan with validated coverage, current timestamps, finite odometry and current odom TF. A circular distance threshold is conservative but not a swept-volume, blind-zone, balance, or braking certification. The robot's body, feet, hands and obstacles outside the 2D scan plane are not covered by this check. Unknown or missing scan beams block motion unless explicit reviewed no-return semantics are supplied; all-infinite scans still fail. Candidate watchdog durations are not physical stopping guarantees.
+* The bridge requests disarm on errors; the worker makes a best-effort StopMove request on normal/exceptional exit after a velocity attempt. A return code is not proof of physical stop. A stuck process, killed process, power loss or DDS loss may prevent delivery. A stop uncertainty latch is process-local, not durable or a physical E-stop. Blocking SDK calls prevent hard real-time deadlines. The command topic remains unstamped and the enable service remains unauthenticated; use an isolated trusted network and vendor safety procedure. Do not bypass the bridge by directly running the worker or other movement publishers.
+* `run_nav.sh` now starts Nav2 inactive. Patrol requests disarm on route completion/failure in real environment and attempts to cancel an accepted or late-accepted goal. Cancellation acknowledgement is not proof of a completed stop.
+* Before movement, verify actual model/firmware/permissions, scan/odom and TF frames, sensor time synchronization, blind zones and full coverage, body envelope, supervised stopping behavior including loss of communications, and vendor physical stop procedure. Use the hardware inventory candidate to record observations. Do not use the candidate files as measured values. No hardware tests are claimed here.
+* `G1_PREFLIGHT_NO_BACKUP=1` skips the small source tarball and D-drive copy for the preflight only; local report and dependency inventory remain. No WSL export is performed.
G1_EMBEDDED_SAFETY_PATCH_EOF
if git apply --check "$PATCH"; then
    git apply "$PATCH"
    echo "Safety patch applied. No robot or ROS nodes started."
elif git apply --reverse --check "$PATCH" 2>/dev/null; then
    echo "Safety patch already applied. No changes made."
else
    echo "Patch does not match local files; no changes made." >&2
    exit 1
fi
