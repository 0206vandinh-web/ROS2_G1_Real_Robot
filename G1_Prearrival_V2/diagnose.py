"""Read-only ROS graph, timestamp progression and Nav2 GetState diagnostic. Never arms motion."""
import argparse, collections, json, math, os, time
from pathlib import Path

class Stream:
    def __init__(self): self.count=0; self.advances=0; self.regressions=0; self.stamp=None; self.receipt=None; self.valid=False; self.frame=None
    def add(self,stamp,receipt,valid,frame):
        self.count+=1
        if self.stamp is not None and stamp>self.stamp: self.advances+=1
        if self.stamp is not None and stamp<self.stamp: self.regressions+=1
        self.stamp=stamp; self.receipt=receipt; self.valid=valid; self.frame=frame
    def report(self,now,wall,max_age):
        age=None if self.receipt is None else now-self.receipt
        stamp_age=None if self.stamp is None else wall-self.stamp
        ok=(self.count>=3 and self.advances>=2 and self.regressions==0 and self.valid and self.stamp>0 and 0<=age<=max_age and -.05<=stamp_age<=max_age)
        return dict(ok=ok,count=self.count,advances=self.advances,regressions=self.regressions,receipt_age_s=age,stamp_age_s=stamp_age,frame=self.frame)

def valid_odom(m):
    p=m.pose.pose.position;q=m.pose.pose.orientation;v=m.twist.twist
    return bool(m.header.frame_id and m.child_frame_id and all(map(math.isfinite,[p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.linear.x,v.linear.y,v.linear.z,v.angular.x,v.angular.y,v.angular.z])) and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.01)

def valid_scan(m):
    return bool(m.header.frame_id and len(m.ranges)>1 and all(map(math.isfinite,[m.range_min,m.range_max,m.angle_min,m.angle_max,m.angle_increment])) and 0<=m.range_min<m.range_max and m.angle_increment>0 and m.angle_max>m.angle_min and abs(m.angle_min+(len(m.ranges)-1)*m.angle_increment-m.angle_max)<=max(.001,abs(m.angle_increment)*1.5) and any(math.isfinite(v) and m.range_min<=v<=m.range_max for v in m.ranges))

def main():
    p=argparse.ArgumentParser();p.add_argument('kind',choices=['hardware','nav']);p.add_argument('--seconds',type=float,default=12);p.add_argument('--age',type=float,default=.5);p.add_argument('--scan',default='/scan');p.add_argument('--odom',default='/odom');p.add_argument('--base',default='base_link');p.add_argument('--root',default='pelvis');p.add_argument('--map-frame',default='map');p.add_argument('--odom-frame',default='odom');p.add_argument('--joint-topic');p.add_argument('--lowstate');p.add_argument('--output',default='logs/g1_v2_diagnostic.json');a=p.parse_args()
    if not 3<=a.seconds<=120 or not .1<=a.age<=2:p.error('duration 3..120; age .1..2 seconds (diagnostic only)')
    if os.environ.get('ROS_DOMAIN_ID')!='0' or os.environ.get('ROS_LOCALHOST_ONLY')!='0' or not os.environ.get('G1_REAL_NIC') or os.environ.get('G1_REAL_NIC')=='lo':p.error('Use confirmed real NIC environment; no mock evidence accepted')
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import LaserScan,JointState
    from nav_msgs.msg import Odometry,OccupancyGrid
    from lifecycle_msgs.srv import GetState
    from tf2_ros import Buffer,TransformListener
    from rclpy.action.graph import get_action_names_and_types
    rclpy.init(args=[]);n=Node('g1_v2_readonly_diagnostics');tf=Buffer();listener=TransformListener(tf,n);streams={};subs=[]; low={'count':0,'last':None,'machine':None,'tick':None,'changes':0,'valid':False};grid={'valid':False}; clients={};futures={}
    def stamp(t):return t.sec+t.nanosec/1e9
    def watch(key,typ,topic,check):
        s=streams[key]=Stream()
        def cb(m):s.add(stamp(m.header.stamp),time.monotonic(),check(m),m.header.frame_id)
        subs.append(n.create_subscription(typ,topic,cb,qos_profile_sensor_data))
    watch('scan',LaserScan,a.scan,valid_scan);watch('odom',Odometry,a.odom,lambda m:valid_odom(m) and m.header.frame_id==a.odom_frame and m.child_frame_id==a.base)
    if a.joint_topic:watch('joint',JointState,a.joint_topic,lambda m:bool(m.name) and len(m.name)==len(m.position)==len(set(m.name)) and all(map(math.isfinite,m.position)))
    if a.lowstate:
        from unitree_hg.msg import LowState
        def cb(m):
            tick=int(m.tick);low['changes']+=int(low['tick'] is not None and tick!=low['tick']);low.update(count=low['count']+1,last=time.monotonic(),machine=int(m.mode_machine),tick=tick,valid=bool(m.motor_state) and all(math.isfinite(x.q) and math.isfinite(x.dq) for x in m.motor_state))
        subs.append(n.create_subscription(LowState,a.lowstate,cb,qos_profile_sensor_data))
    def mapcb(m):grid.update(valid=m.header.frame_id==a.map_frame and m.info.width>0 and m.info.height>0 and m.info.resolution>0 and len(m.data)==m.info.width*m.info.height)
    subs.append(n.create_subscription(OccupancyGrid,'/map',mapcb,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    pairs=[(a.odom_frame,a.base)]+([(a.map_frame,a.base)] if a.kind=='nav' else [])
    for parent,child in pairs:streams[parent+'->'+child]=Stream()
    if a.kind=='nav':
        for name in ('controller_server','planner_server','bt_navigator','behavior_server','waypoint_follower'):
            clients[name]=n.create_client(GetState,'/'+name+'/get_state')
    try:
        end=time.monotonic()+a.seconds;next_tf=0
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.05);now=time.monotonic()
            if now>=next_tf:
                next_tf=now+.1
                for parent,child in pairs:
                    try:
                        t=tf.lookup_transform(parent,child,Time());q=t.transform.rotation;v=t.transform.translation
                        streams[parent+'->'+child].add(stamp(t.header.stamp),now,all(map(math.isfinite,[v.x,v.y,v.z,q.x,q.y,q.z,q.w])) and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.01,parent)
                    except Exception:pass
                for name,c in clients.items():
                    if name not in futures and c.service_is_ready():futures[name]=c.call_async(GetState.Request())
        now=time.monotonic();wall=n.get_clock().now().nanoseconds/1e9;reports={k:s.report(now,wall,a.age) for k,s in streams.items()}
        stamps=[streams[k].stamp for k in ('scan','odom')];skew=None if None in stamps else abs(stamps[0]-stamps[1]);clock_ok=skew is not None and skew<=a.age
        scan_frame=streams['scan'].frame
        try:scan_tf_ok=bool(scan_frame) and tf.can_transform(a.base,scan_frame,Time())
        except Exception:scan_tf_ok=False
        nodes=collections.Counter((ns.rstrip('/')+'/'+name) for name,ns in n.get_node_names_and_namespaces());duplicates=[k for k,v in nodes.items() if v>1]
        lifecycle={name:(futures[name].result().current_state.label if name in futures and futures[name].done() and futures[name].exception() is None else 'unavailable') for name in clients}
        actions=dict(get_action_names_and_types(n));action_ok='nav2_msgs/action/NavigateToPose' in actions.get('/navigate_to_pose',[])
        pubs={k:n.count_publishers(t) for k,t in [('scan',a.scan),('odom',a.odom)]}; low_ok=not a.lowstate or (low['valid'] and low['count']>=3 and low['changes']>=2 and now-low['last']<=a.age)
        ok=all(x['ok'] for x in reports.values()) and clock_ok and scan_tf_ok and not duplicates and all(v==1 for v in pubs.values()) and low_ok
        if a.kind=='nav':ok=ok and grid['valid'] and action_ok and all(x=='active' for x in lifecycle.values())
        report=dict(result='PASS_DIAGNOSTIC_ONLY' if ok else 'NOT_READY',mode=a.kind,streams=reports,scan_odom_skew_s=skew,scan_to_base_tf_available=scan_tf_ok,duplicate_nodes=duplicates,publisher_counts=pubs,lowstate=low if a.lowstate else None,map=grid,lifecycle=lifecycle,action_visible=action_ok,physical_motion_authorized=False,note='Not a safety clearance. No activation or commands sent; thresholds diagnostic only.')
        out=Path(a.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(report,indent=2,ensure_ascii=False));print(json.dumps(report,indent=2,ensure_ascii=False));return 0 if ok else 1
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':raise SystemExit(main())
