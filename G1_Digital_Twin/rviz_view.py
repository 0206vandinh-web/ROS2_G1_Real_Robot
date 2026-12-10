import sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster
from common import read, fresh
from map_markers import markers as grid_markers
from rclpy.executors import ExternalShutdownException
class View(Node):
    def __init__(self,path):
        super().__init__('g1_twin_rviz'); self.path=path; self.mid=None; self.last=None; self.map_known=False; self.last_draw=0.
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.maps=self.create_publisher(OccupancyGrid,'/twin/map',qos); self.grid=self.create_publisher(MarkerArray,'/twin/map_markers',qos); self.marks=self.create_publisher(MarkerArray,'/twin/markers',qos); self.joints=self.create_publisher(JointState,'/twin/joint_states',10); self.tf=TransformBroadcaster(self); self.create_timer(.05,self.tick)
    def tick(self):
        try: s=read(self.path)
        except (OSError,ValueError): s={}
        stamp=self.get_clock().now().to_msg(); valid=fresh(s)
        def marker(i,typ,pos,scale,color,text=''):
            m=Marker(); m.header.frame_id='map'; m.header.stamp=stamp; m.ns='twin'; m.id=i; m.type=typ; m.pose.orientation.w=1.; m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,pos); m.scale.x,m.scale.y,m.scale.z=map(float,scale); m.color.r,m.color.g,m.color.b,m.color.a=map(float,color); m.text=text; return m
        reset=Marker(); reset.action=Marker.DELETEALL; reset.header.frame_id='map'; reset.header.stamp=stamp; arr=[reset]
        if valid:
            t=TransformStamped(); t.header.frame_id='map'; t.child_frame_id='pelvis'; t.header.stamp=stamp; t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,s['position']); t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,s['quaternion']); self.tf.sendTransform(t)
            j=JointState(); j.header.stamp=stamp; j.name=list(s['joints']); j.position=list(map(float,s['joints'].values())); self.joints.publish(j)
            if s.get('map') and (not self.map_known or s.get('map_id')!=self.mid):
                g=s['map']; m=OccupancyGrid(); m.header.frame_id='map'; m.header.stamp=stamp; m.info.width=int(g['width']); m.info.height=int(g['height']); m.info.resolution=float(g['resolution']); o=g['origin']; m.info.origin.position.x,m.info.origin.position.y,m.info.origin.position.z=map(float,o[:3]); m.info.origin.orientation.x,m.info.origin.orientation.y,m.info.origin.orientation.z,m.info.origin.orientation.w=map(float,o[3:]); m.data=list(map(int,g['data'])); self.maps.publish(m); self.mid=s['map_id']; self.map_known=True
                try:self.grid.publish(grid_markers(g,stamp))
                except ValueError as e:self.get_logger().error(str(e));self.grid.publish(grid_markers(None,stamp))
            elif not s.get('map') and self.map_known:
                self.grid.publish(grid_markers(None,stamp));self.map_known=False;self.mid=None
            if time.monotonic()-self.last_draw<.2 and self.last and not self.last.startswith('STALE'):return
            self.last_draw=time.monotonic()
            for i,(key,c) in enumerate([('plan',(.1,.4,1,1)),('trail',(.1,.9,.2,1))],1):
                if len(s.get(key,[]))>1:
                    m=marker(i,Marker.LINE_STRIP,(0,0,0),(.07,0,0),c); m.points=[Point(x=float(x),y=float(y),z=.06+i*.02) for x,y in s[key]]; arr.append(m)
            for i,(x,y) in enumerate(s.get('waypoints',[])):
                n=s.get('completed'); c=(.1,.9,.2,1) if n is not None and i<n else (1,.65,.1,1) if n==i else (.1,.4,1,1)
                arr.extend([marker(100+i,Marker.SPHERE,(x,y,.15),(.25,.25,.25),c),marker(10000+i,Marker.TEXT_VIEW_FACING,(x,y,.5),(0,0,.24),c,f'P{i+1}')])
            text=f"{s['mode']} | {s['status']} | {s.get('completed')}/{s.get('total')} | {s.get('progress')}%"; p=s['position']
        else:
            if self.map_known:self.grid.publish(grid_markers(None,stamp));self.map_known=False;self.mid=None
            text='STALE / NO VALID STATE — last pose not live'; p=[0,0,0]
            if self.last==text and time.monotonic()-self.last_draw<.2:return
            self.last_draw=time.monotonic()
        arr.append(marker(90000,Marker.TEXT_VIEW_FACING,(p[0],p[1],p[2]+1.2),(0,0,.25),(1,.8,.1,1) if valid else (1,.15,.1,1),text)); self.marks.publish(MarkerArray(markers=arr))
        if text!=self.last: self.get_logger().info(text); self.last=text
rclpy.init(args=[]); n=View(sys.argv[1])
try: rclpy.spin(n)
except (KeyboardInterrupt,ExternalShutdownException): pass
finally: n.destroy_node(); rclpy.try_shutdown()
