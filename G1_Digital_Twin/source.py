"""Mock shared snapshot producer, or passive ROS2 observer on an explicitly selected domain."""
import argparse, hashlib, json, math, time
from pathlib import Path
from common import Model, atomic, demo_state

def main():
    p=argparse.ArgumentParser(); p.add_argument('mode',choices=['demo','observe']); p.add_argument('--model',required=True); p.add_argument('--state',required=True); p.add_argument('--joint-topic',default='/joint_states'); p.add_argument('--map-topic',default='/map'); p.add_argument('--plan-topic',default='/plan'); p.add_argument('--progress-topic',default='/patrol/progress'); p.add_argument('--map-frame',default='map'); p.add_argument('--root-frame',default='pelvis'); p.add_argument('--lowstate-topic'); p.add_argument('--joint-map'); p.add_argument('--confirmed',action='store_true'); a=p.parse_args(); model=Model(a.model)
    if a.mode=='demo':
        start=time.monotonic(); trail=[]; last=None
        try:
            while True:
                s=demo_state(model,time.monotonic()-start,trail); s['monotonic_time']=time.monotonic(); atomic(a.state,s); k=(s['status'],s['completed'],s['progress']//10)
                if k!=last: print(f"DEMO ONLY | {s['status']} | {s['completed']}/4 | {s['progress']}% distance",flush=True); last=k
                time.sleep(.10) # 10 Hz default to reduce WSL contention; no safety timing change
        except KeyboardInterrupt: pass
        finally: atomic(a.state,{'valid':False,'mode':'DEMO','wall_time':time.time(),'status':'STOPPED'})
        return
    if not a.confirmed: p.error('observe requires --confirmed after hardware frame/joint mapping review')
    if bool(a.lowstate_topic)!=bool(a.joint_map): p.error('--lowstate-topic and --joint-map must be used together')
    mapping=None
    if a.joint_map:
        mapping=json.loads(Path(a.joint_map).read_text())
        if set(mapping)!=set(model.moving): p.error('joint map must cover exact URDF movable joints')
        if any(type(v.get('index'))!=int or v['index']<0 or v.get('sign') not in (-1,1) or not math.isfinite(v.get('offset_rad',float('nan'))) for v in mapping.values()): p.error('invalid index/sign/offset')
        if len({v['index'] for v in mapping.values()})!=len(mapping): p.error('duplicate motor index')
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import OccupancyGrid, Path
    from std_msgs.msg import String
    from tf2_ros import Buffer,TransformListener
    class Observer(Node):
        def __init__(self):
            super().__init__('g1_twin_readonly_observer'); self.j=None; self.grid=None; self.map_id=None; self.plan=[]; self.plan_time=0; self.progress={}; self.trail=[]; self.prev=None; self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
            if mapping is None: self.create_subscription(JointState,a.joint_topic,self.joint,qos_profile_sensor_data)
            else:
                from unitree_hg.msg import LowState
                self.create_subscription(LowState,a.lowstate_topic,self.lowstate,qos_profile_sensor_data)
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid,a.map_topic,self.map,qos); self.create_subscription(Path,a.plan_topic,self.path,qos_profile_sensor_data); self.create_subscription(String,a.progress_topic,self.prog,qos_profile_sensor_data); self.create_timer(.10,self.tick)
        def joint(self,m): self.j=m
        def lowstate(self,m):
            # LowState has no ROS Header; receipt-time approximation only, not hardware time sync.
            try:
                j=JointState(); j.header.stamp=self.get_clock().now().to_msg(); j.name=list(mapping); j.position=[m.motor_state[v['index']].q*v['sign']+v['offset_rad'] for v in mapping.values()]; self.j=j
            except (IndexError,ValueError,TypeError): self.j=None
        def map(self,m):
            if m.header.frame_id!=a.map_frame: self.grid=None; return
            if m.info.width*m.info.height>4000000 or m.info.resolution<=0: self.grid=None; return
            o=m.info.origin; grid=dict(width=m.info.width,height=m.info.height,resolution=m.info.resolution,origin=[o.position.x,o.position.y,o.position.z,o.orientation.x,o.orientation.y,o.orientation.z,o.orientation.w],data=list(m.data)); mid=hashlib.sha256(json.dumps(grid,sort_keys=True).encode()).hexdigest()
            if mid!=self.map_id: self.trail=[]; self.plan=[]; self.progress={}
            self.map_id=mid; self.grid=grid
        def path(self,m):
            pts=[[p.pose.position.x,p.pose.position.y] for p in m.poses]
            self.plan=pts if m.header.frame_id==a.map_frame and all(p.header.frame_id in ('',a.map_frame) for p in m.poses) and all(math.isfinite(v) for p in pts for v in p) else []
            self.plan_time=time.monotonic()
        def prog(self,m):
            try:
                d=json.loads(m.data); n=d['completed']; t=d['total']; pts=d['waypoints']; status=d['status']
                if d.get('source')!='REAL_EXECUTOR_RESULT' or type(n)!=int or type(t)!=int or not 0<=n<=t or len(pts)!=t or any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in pts) or not isinstance(status,str) or d['frame_id']!=a.map_frame: raise ValueError()
                self.progress=dict(completed=n,total=t,waypoints=pts,status=status[:80],progress=round(100*n/t) if t else None,received=time.monotonic())
            except (ValueError,KeyError,TypeError): self.progress={}
        def tick(self):
            try:
                j=self.j
                if j is None or len(j.name)!=len(j.position) or len(set(j.name))!=len(j.name): raise ValueError('joint input missing/invalid')
                age=(self.get_clock().now()-Time.from_msg(j.header.stamp)).nanoseconds/1e9
                if not 0<=age<=.5: raise ValueError('stale joint data')
                angles=dict(zip(j.name,j.position)); angles={n:angles[n] for n in model.moving}
                if not all(math.isfinite(v) for v in angles.values()): raise ValueError('invalid joint')
                # TF at the joint sample timestamp, not a command-derived pose.
                t=self.tf.lookup_transform(a.map_frame,a.root_frame,Time() if mapping is not None else Time.from_msg(j.header.stamp));
                if mapping is not None:
                    ta=(self.get_clock().now()-Time.from_msg(t.header.stamp)).nanoseconds/1e9
                    if not 0<=ta<=.3: raise ValueError('stale TF in receipt-time lowstate mode')
                x=t.transform.translation; q=t.transform.rotation; pos=[x.x,x.y,x.z]; quat=[q.x,q.y,q.z,q.w]
                if not all(math.isfinite(v) for v in pos+quat) or abs(sum(v*v for v in quat)-1)>.01: raise ValueError('invalid root pose')
                if not self.trail or math.dist(pos[:2],self.trail[-1])>.05: self.trail.append(pos[:2]); self.trail=self.trail[-1000:]
                d=self.progress if self.progress and time.monotonic()-self.progress['received']<2 else {}
                if not d and self.progress.get('status') in ('DONE','FAILED_OR_CANCELLED','DISARM_UNCONFIRMED'):
                    d={**self.progress,'status':'LAST RESULT: '+self.progress['status']}
                s=dict(mode='OBSERVED_RECEIPT_TIME' if mapping is not None else 'OBSERVED',valid=True,wall_time=time.time(),position=pos,quaternion=quat,joints=angles,map=self.grid,map_id=self.map_id,plan=self.plan if time.monotonic()-self.plan_time<5 else [],trail=self.trail,waypoints=d.get('waypoints',[]),completed=d.get('completed'),total=d.get('total'),status=d.get('status','PROGRESS UNKNOWN'),progress=d.get('progress'))
            except Exception as e: s=dict(mode='OBSERVED',valid=False,wall_time=time.time(),status='NO VALID STATE: '+str(e)[:160]); self.trail=[]
            s['monotonic_time']=time.monotonic(); atomic(a.state,s)
    rclpy.init(args=[]); node=Observer()
    try: rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally: atomic(a.state,dict(valid=False,mode='OBSERVED',wall_time=time.time(),status='STOPPED')); node.destroy_node(); rclpy.try_shutdown()
if __name__=='__main__': main()
