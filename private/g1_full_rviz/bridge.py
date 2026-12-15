#!/usr/bin/env python3
import copy, json, math, os, signal, statistics, subprocess, sys, time
from collections import defaultdict, deque
from pathlib import Path
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from nav_msgs.msg import Odometry, Path as PathMsg
from sensor_msgs.msg import PointCloud2, LaserScan, JointState, Imu
from geometry_msgs.msg import TransformStamped, PoseStamped
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster, Buffer, TransformListener
from unitree_hg.msg import LowState
from configure import cfg, urdf, D

ODOM='/dog_odom'; CLOUD='/utlidar/cloud_livox_mid360'; LOW='/lowstate'
V='/g1_viz'; NS=1_000_000_000

def nsec(stamp): return int(stamp.sec)*NS+int(stamp.nanosec)
def shift(stamp, offset): return Time(nanoseconds=nsec(stamp)+offset).to_msg()
def finite(vals): return all(math.isfinite(float(v)) for v in vals)
def qvals(q): return [q.x,q.y,q.z,q.w]
def normq(vals): return finite(vals) and abs(sum(x*x for x in vals)-1)<0.1

def make_tf(parent, child, stamp, xyz, quat):
    t=TransformStamped(); t.header.frame_id=parent; t.child_frame_id=child; t.header.stamp=stamp
    t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,xyz)
    t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,quat)
    return t

def rpyquat(r,p,y):
    cr,sr=math.cos(r/2),math.sin(r/2); cp,sp=math.cos(p/2),math.sin(p/2); cy,sy=math.cos(y/2),math.sin(y/2)
    return [sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy]

def spin_for(node, sec):
    end=time.monotonic()+sec
    while rclpy.ok() and time.monotonic()<end: rclpy.spin_once(node,timeout_sec=0.1)

class Probe(Node):
    def __init__(self):
        super().__init__('g1_viz_probe'); self.samples=defaultdict(list); self.count=defaultdict(int); self.first={}; self.seen=set()
        for name,typ in [(ODOM,Odometry),(CLOUD,PointCloud2),(LOW,LowState)]: self.add(name,typ)
    def add(self,name,typ):
        if name in self.seen: return
        self.create_subscription(typ,name,lambda m,n=name:self.recv(n,m),qos_profile_sensor_data); self.seen.add(name)
    def discover(self):
        from rosidl_runtime_py.utilities import get_message
        for name,types in self.get_topic_names_and_types():
            if name in self.seen or len(types)!=1: continue
            if name in ('/secondary_imu','/lf/bmsstate','/joint_states','/unitree/slam_mapping/odom','/unitree/slam_mapping/points','/map') or ('imu' in name.lower() and name.startswith('/utlidar/')):
                try: self.add(name,get_message(types[0]))
                except Exception as e: print('Optional topic type unavailable:',name,types,e)
    def recv(self,name,msg):
        self.count[name]+=1
        if hasattr(msg,'header') and nsec(msg.header.stamp)>0 and len(self.samples[name])<1000:
            self.samples[name].append((self.get_clock().now().nanoseconds-nsec(msg.header.stamp))/NS)
        if name not in self.first:
            details=[]
            if hasattr(msg,'header'): details+=['frame='+str(msg.header.frame_id)]
            if hasattr(msg,'child_frame_id'): details+=['child='+str(msg.child_frame_id)]
            if hasattr(msg,'width'): details+=['width='+str(msg.width)]
            if hasattr(msg,'mode_pr'): details+=['mode_pr='+str(msg.mode_pr),'mode_machine='+str(msg.mode_machine),'motor_count='+str(len(msg.motor_state)),'tick='+str(msg.tick)]
            self.first[name]=' '.join(details)
    def run(self):
        # A new probe invalidates the earlier session clock file.
        p=D/'session_clock.json'; p.unlink(missing_ok=True)
        print('Sampling robot data for 45 seconds...',flush=True)
        for _ in range(15): self.discover(); spin_for(self,3)
        for name in sorted(self.seen):
            ss=self.samples[name]; extra=f' median_age={statistics.median(ss):.4f}s range={min(ss):.4f}..{max(ss):.4f}s' if ss else ''
            print(f'{name} count={self.count[name]} {self.first.get(name, "NO DATA")}{extra}')
        required=all(self.count[n]>=3 for n in (ODOM,CLOUD,LOW))
        a,b=self.samples[ODOM],self.samples[CLOUD]
        if not required or not a or not b:
            print('FAIL: core telemetry not stable enough'); return 2
        med_a,med_b=statistics.median(a),statistics.median(b)
        common=abs(med_a-med_b)<0.25 and max(a)-min(a)<0.5 and max(b)-min(b)<0.5
        result={'time':time.time(),'odom_age':med_a,'cloud_age':med_b,'common_preview_offset':common,'offset_ns':int(med_a*NS) if common and abs(med_a)>0.5 else 0}
        p.write_text(json.dumps(result,indent=2)); print('Clock report:',json.dumps(result))
        if not common: print('WARNING: no stable common clock offset. No preview time correction will be used.')
        if max(abs(med_a),abs(med_b))>0.5: print('WARNING: clock mismatch; native-clock SLAM prohibited until corrected.')
        return 0

class OdomBridge(Node):
    def __init__(self,c):
        super().__init__('g1_viz_odom_bridge'); self.c=c
        p=D/'session_clock.json'
        if not p.exists(): raise RuntimeError('Run probe first')
        clock=json.loads(p.read_text()); self.offset=clock['offset_ns'] if c['clock_mode']=='preview' else 0
        if c['clock_mode'] not in ('raw','preview'): raise RuntimeError('Invalid clock_mode')
        print(f'Clock mode {c["clock_mode"]}, preview uses local receive timestamps. Originals are untouched.',flush=True)
        self.tf=TransformBroadcaster(self)
        self.odom_pub=self.create_publisher(Odometry,V+'/odom',10); self.cloud_pub=self.create_publisher(PointCloud2,V+'/cloud',qos_profile_sensor_data)
        self.path_pub=self.create_publisher(PathMsg,V+'/path',10); self.marker_pub=self.create_publisher(Marker,V+'/status',10)
        self.poses=deque(maxlen=2000); self.last_pose=None; self.last_path_pub=0.; self.last_stamp=0; self.last_cloud=0; self.latest=None; self.latest_low=None; self.last_odom_recv=0.; self.last_low_recv=0.
        self.create_subscription(Odometry,ODOM,self.on_odom,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,CLOUD,self.on_cloud,qos_profile_sensor_data)
        self.create_subscription(LowState,LOW,self.on_low,qos_profile_sensor_data)
        self.create_timer(0.5,self.status)
        self.clock_samples={'odom':[], 'cloud':[]}
        self.create_timer(5.0,self.clock_report)
    def on_low(self,m): self.latest_low=m; self.last_low_recv=time.monotonic()
    def on_odom(self,m):
        if m.header.frame_id!='odom' or m.child_frame_id!='robot_center':
            self.get_logger().error(f'Unexpected odom frames {m.header.frame_id}->{m.child_frame_id}',throttle_duration_sec=5.0); return
        if nsec(m.header.stamp)<=0: return
        p=m.pose.pose.position; q=m.pose.pose.orientation; xyz=[p.x,p.y,p.z]
        if not finite(xyz) or not normq(qvals(q)): return
        raw=nsec(m.header.stamp)
        if self.last_stamp and raw<self.last_stamp-NS:
            self.get_logger().error('Odom time jumped backward; restart probe and nodes.',throttle_duration_sec=2.0); return
        if raw<self.last_stamp: return
        self.last_stamp=raw; self.last_odom_recv=time.monotonic()
        self.clock_samples['odom'].append(
            (self.get_clock().now().nanoseconds-raw)/NS
        )
        m.header.stamp=self.get_clock().now().to_msg() if self.c['clock_mode']=='preview' else m.header.stamp
        self.tf.sendTransform(make_tf('odom','robot_center',m.header.stamp,xyz,qvals(q)))
        self.odom_pub.publish(m); self.latest=m
        if self.last_pose is None or math.dist(xyz,self.last_pose)>=0.03:
            pose=PoseStamped(); pose.header=copy.deepcopy(m.header); pose.pose=copy.deepcopy(m.pose.pose); self.poses.append(pose); self.last_pose=xyz
        if time.monotonic()-self.last_path_pub>=0.2:
            path=PathMsg(); path.header=m.header; path.poses=list(self.poses); self.path_pub.publish(path); self.last_path_pub=time.monotonic()
    def on_cloud(self,m):
        if m.header.frame_id!='livox_frame':
            self.get_logger().error(f'Unexpected cloud frame {m.header.frame_id}',throttle_duration_sec=5.0); return
        raw=nsec(m.header.stamp)
        if raw<=0 or raw<self.last_cloud: return
        self.clock_samples['cloud'].append(
            (self.get_clock().now().nanoseconds-raw)/NS
        )
        self.last_cloud=raw; m.header.stamp=self.get_clock().now().to_msg() if self.c['clock_mode']=='preview' else m.header.stamp; self.cloud_pub.publish(m)
    def clock_report(self):
        print("===== RAW CLOCK REPORT =====", flush=True)
        for name, values in self.clock_samples.items():
            if values:
                print(
                    name,
                    "count=", len(values),
                    "median=", round(statistics.median(values),4),
                    "min=", round(min(values),4),
                    "max=", round(max(values),4),
                    "span=", round(max(values)-min(values),4),
                    flush=True
                )
            else:
                print(name, "NO DATA", flush=True)
            values.clear()

    def status(self):
        if self.latest is None: return
        m=self.latest; p=m.pose.pose.position; q=m.pose.pose.orientation; t=m.twist.twist
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        msg=Marker(); msg.header=copy.deepcopy(m.header); msg.ns='g1_real_telemetry'; msg.id=1; msg.type=Marker.TEXT_VIEW_FACING
        msg.pose.position.x=p.x; msg.pose.position.y=p.y; msg.pose.position.z=p.z+0.7; msg.pose.orientation.w=1.0
        msg.scale.z=0.04; msg.color.r=1.0; msg.color.g=1.0; msg.color.b=1.0; msg.color.a=1.0; msg.lifetime=Duration(seconds=1.2).to_msg()
        age=time.monotonic()-self.last_odom_recv
        if age>2: msg.action=Marker.DELETE; self.marker_pub.publish(msg); return
        text=f'XYZ {p.x:.2f} {p.y:.2f} {p.z:.2f} m | yaw {math.degrees(yaw):.1f} deg\nv {t.linear.x:.2f} {t.linear.y:.2f} {t.linear.z:.2f} m/s | wz {t.angular.z:.2f} rad/s'
        if self.latest_low is not None and time.monotonic()-self.last_low_recv<2:
            r=self.latest_low.imu_state.rpy; text+=f'\nIMU RPY {math.degrees(r[0]):.1f} {math.degrees(r[1]):.1f} {math.degrees(r[2]):.1f} deg (raw)'
        if self.c['clock_mode']=='preview': text+='\nPREVIEW CLOCK ONLY - NOT SLAM'
        msg.text=text; self.marker_pub.publish(msg)

class ModelBridge(Node):
    def __init__(self,c):
        super().__init__('g1_viz_model_bridge'); self.c=c; self.child=None; self.root=None; self.last=0.; self.mode_ok=False
        self.jpub=self.create_publisher(JointState,V+'/joint_states',10); self.ipub=self.create_publisher(Imu,V+'/imu',qos_profile_sensor_data)
        self.create_subscription(LowState,LOW,self.on_low,qos_profile_sensor_data)
        if c['model_confirmed']:
            r,self.root,links=urdf(c)
            # Validate everything before starting the subprocess.
            transforms=[]
            if c['extrinsics_verified']:
                seen=set()
                for v in c['static_transforms']:
                    pa,ch=v['parent'],v['child']; xyz=v['xyz']; rpy=v['rpy']
                    if not pa or not ch or pa==ch or ch in seen or len(xyz)!=3 or len(rpy)!=3 or not finite(xyz+rpy): raise ValueError('Invalid static transform')
                    if ch=='robot_center' or (ch in links and ch!=self.root): raise ValueError('Static transform would override an existing joint')
                    seen.add(ch); transforms.append(make_tf(pa,ch,self.get_clock().now().to_msg(),xyz,rpyquat(*rpy)))
            self.st=StaticTransformBroadcaster(self)
            if transforms: self.st.sendTransform(transforms)
            xml=ET.tostring(r,encoding='unicode'); params=D/'robot_description.generated.yaml'
            import yaml
            params.write_text(yaml.safe_dump({'g1_viz_robot_state_publisher':{'ros__parameters':{'robot_description':xml,'publish_frequency':30.0,'ignore_timestamp':False}}},sort_keys=False))
            self.child=subprocess.Popen(['ros2','run','robot_state_publisher','robot_state_publisher','--ros-args','-r','__node:=g1_viz_robot_state_publisher','--params-file',str(params),'-r','/joint_states:='+V+'/joint_states','-r','/robot_description:='+V+'/robot_description','-r','/tf:='+V+'/tf','-r','/tf_static:='+V+'/tf_static'],start_new_session=True)
            print('URDF model started:',self.root,flush=True)
        else: print('MODEL LOCKED: set model_confirmed only after exact model and joint mapping verified. Raw IMU still available.',flush=True)
        if not c['extrinsics_verified']: print('Extrinsics unverified: no artificial robot/lidar transform.',flush=True)
        self.create_timer(1.0,self.monitor)
    def monitor(self):
        if self.child and self.child.poll() is not None: raise RuntimeError('robot_state_publisher stopped')
    def on_low(self,m):
        now=time.monotonic()
        if now-self.last<1/30: return
        self.last=now; stamp=self.get_clock().now().to_msg(); i=m.imu_state
        vals=list(i.quaternion)
        if len(vals)==4 and normq(vals) and finite(list(i.gyroscope)+list(i.accelerometer)):
            imu=Imu(); imu.header.stamp=stamp; imu.header.frame_id=self.c['imu_frame']; imu.orientation.w,imu.orientation.x,imu.orientation.y,imu.orientation.z=map(float,vals)
            imu.angular_velocity.x,imu.angular_velocity.y,imu.angular_velocity.z=map(float,i.gyroscope)
            imu.linear_acceleration.x,imu.linear_acceleration.y,imu.linear_acceleration.z=map(float,i.accelerometer); self.ipub.publish(imu)
        if not self.c['model_confirmed']: return
        if int(m.mode_pr)!=0:
            self.get_logger().warning('Non-PR mode: not publishing joint angles; no mode changes commanded.',throttle_duration_sec=3.0); return
        names=list(self.c['joint_map']); indices=[self.c['joint_map'][name] for name in names]
        if not indices or max(indices)>=len(m.motor_state): return
        positions=[float(m.motor_state[i].q) for i in indices]; speeds=[float(m.motor_state[i].dq) for i in indices]
        if not finite(positions+speeds): return
        j=JointState(); j.header.stamp=stamp; j.name=names; j.position=positions; j.velocity=speeds; self.jpub.publish(j)
    def close(self):
        if self.child and self.child.poll() is None:
            os.killpg(self.child.pid,signal.SIGINT)
            try: self.child.wait(timeout=5)
            except subprocess.TimeoutExpired: os.killpg(self.child.pid,signal.SIGKILL); self.child.wait()

class Check(Node):
    def __init__(self,c,mapping=False):
        super().__init__('g1_viz_mapping_check' if mapping else 'g1_viz_check'); self.c=c; self.mapping=mapping; self.buf=Buffer(); self.listener=TransformListener(self.buf,self)
        self.count=defaultdict(int); self.latest={}; self.age=defaultdict(list); self.recent=defaultdict(lambda:deque(maxlen=100))
        for name,typ in [(V+'/scan',LaserScan),(V+'/cloud',PointCloud2),(V+'/odom',Odometry),(V+'/joint_states',JointState),(V+'/imu',Imu),(ODOM,Odometry),(CLOUD,PointCloud2),(LOW,LowState)]:
            self.create_subscription(typ,name,lambda m,n=name:self.recv(n,m),qos_profile_sensor_data)
    def recv(self,n,m):
        self.count[n]+=1; self.latest[n]=m
        if n in (V+'/scan',V+'/cloud'): self.recent[n].append((time.monotonic(),m))
        if hasattr(m,'header') and len(self.age[n])<2000: self.age[n].append((self.get_clock().now().nanoseconds-nsec(m.header.stamp))/NS)
    def can(self,parent,child,stamp=None):
        return bool(self.buf.can_transform(parent,child,Time.from_msg(stamp) if stamp else Time(),timeout=Duration(seconds=0)))
    def run(self):
        spin_for(self,8)
        for n,m in self.latest.items():
            text=f'{n}: count={self.count[n]}'
            if hasattr(m,'header'): text+=f' frame={m.header.frame_id}'
            if self.age[n]: text+=f' median_age={statistics.median(self.age[n]):.3f}s'
            if isinstance(m,LaserScan): text+=f' valid_ranges={sum(math.isfinite(x) and m.range_min<=x<=m.range_max for x in m.ranges)}'
            print(text)
        print('TF odom -> robot_center:',self.can('odom','robot_center'))
        print('TF odom -> livox_frame:',self.can('odom','livox_frame'))
        if not self.mapping: return 0
        base=self.c['slam_base_frame']
        def older(name):
            now=time.monotonic()
            return next((m for t,m in reversed(self.recent[name]) if 0.3<now-t<2.0),None)
        scan=older(V+'/scan'); cloud=older(V+'/cloud')
        ok=all(self.count[n]>=5 for n in [ODOM,CLOUD,LOW,V+'/scan',V+'/cloud',V+'/odom',V+'/joint_states'])
        # Conservative candidate threshold, not a vendor tolerance or guarantee.
        ok=ok and all(self.age[n] and max(abs(x) for x in self.age[n][-20:])<0.5 for n in (ODOM,CLOUD,V+'/odom',V+'/cloud',V+'/scan'))
        ok=ok and scan is not None and cloud is not None
        if ok:
            ok=scan.header.frame_id==self.c['scan_target_frame'] and sum(math.isfinite(x) and scan.range_min<=x<=scan.range_max for x in scan.ranges)>10
            for parent,child,stamp in [('odom',base,scan.header.stamp),(base,scan.header.frame_id,scan.header.stamp),('odom',cloud.header.frame_id,cloud.header.stamp)]:
                good=self.can(parent,child,stamp); print('TF at message time',parent,child,good); ok=ok and good
        print('MAPPING PREFLIGHT:', 'PASS (still requires operator safety and geometry verification)' if ok else 'FAIL: mapping blocked')
        return 0 if ok else 2

def main():
    action=sys.argv[1]; rclpy.init(args=[sys.argv[0]]+sys.argv[2:]); node=None
    try:
        c=cfg()
        if action=='probe': node=Probe(); return node.run()
        if action=='odom': node=OdomBridge(c); rclpy.spin(node)
        elif action=='model': node=ModelBridge(c); rclpy.spin(node)
        elif action in ('check','mapping_check'): node=Check(c,action=='mapping_check'); return node.run()
        else: return 1
        return 0
    except KeyboardInterrupt: return 0
    except Exception as e: print('ERROR:',e,file=sys.stderr); return 1
    finally:
        if node:
            if hasattr(node,'close'): node.close()
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': sys.exit(main())
