"""Read-only ROS process, system Python. No publisher, action client or service client."""
import argparse,json,os,time,math,tempfile
from pathlib import Path


def main():
    p=argparse.ArgumentParser();p.add_argument('--mode',choices=['offline','real-readonly'],required=True);p.add_argument('--scan',default='/scan');p.add_argument('--odom',default='/odom');p.add_argument('--image');p.add_argument('--imu');p.add_argument('--lowstate');p.add_argument('--output',default='logs/g1_api_telemetry.json');a=p.parse_args()
    if a.mode=='offline':
        if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('G1_REAL_NIC') or os.environ.get('ROS_DOMAIN_ID')!='89':p.error('offline requires localhost-only domain 89')
    elif not os.environ.get('G1_REAL_NIC') or os.environ.get('ROS_DOMAIN_ID')!='0' or os.environ.get('ROS_LOCALHOST_ONLY')!='0':p.error('Source confirmed real NIC environment first')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan,Image,Imu
    from nav_msgs.msg import Odometry
    rclpy.init();n=Node('g1_integration_readonly');last={};details={};subs=[]
    from tf2_ros import Buffer,TransformListener
    from rclpy.time import Time
    tf=Buffer();listener=TransformListener(tf,n)
    def recv(key,msg):
        try:
            item={}
            if hasattr(msg,'header'):
                item['frame_id']=msg.header.frame_id
                item['stamp_s']=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            if key=='odom':
                pos=msg.pose.pose.position; q=msg.pose.pose.orientation
                vals=[pos.x,pos.y,pos.z,q.x,q.y,q.z,q.w]
                item['pose_xyz_quaternion']=vals if all(map(math.isfinite,vals)) else None
                item['child_frame_id']=msg.child_frame_id
            elif key=='scan':item['sample_count']=len(msg.ranges)
            elif key=='camera':item['width']=msg.width;item['height']=msg.height
            elif key=='lowstate':item['mode_machine']=int(msg.mode_machine);item['motor_slots']=len(msg.motor_state)
            last[key]=time.monotonic();details[key]=item
        except (TypeError,ValueError,AttributeError):
            last.pop(key,None);details.pop(key,None)
    for key,typ,topic in [('scan',LaserScan,a.scan),('odom',Odometry,a.odom),('camera',Image,a.image),('imu',Imu,a.imu)]:
        if topic:subs.append(n.create_subscription(typ,topic,lambda m,k=key:recv(k,m),qos_profile_sensor_data))
    if a.lowstate:
        from unitree_hg.msg import LowState
        subs.append(n.create_subscription(LowState,a.lowstate,lambda m:recv('lowstate',m),qos_profile_sensor_data))
    out=Path(a.output);out.parent.mkdir(parents=True,exist_ok=True)
    def write():
        now=time.monotonic();ros_now=n.get_clock().now().nanoseconds/1e9
        states={};current={}
        for k in ('scan','odom','camera','imu','lowstate'):
            if k not in last:states[k]='unknown';continue
            item=details[k];age=now-last[k];stamp=item.get('stamp_s')
            fresh=0<=age<.5 and (stamp is None or 0<=ros_now-stamp<.5 and stamp>0)
            states[k]='received_recently' if fresh else 'stale_or_clock_mismatch'
            current[k]={**item,'receipt_age_s':age}
        for parent in ('odom','map'):
            k=parent+'_to_base_link'
            try:
                t=tf.lookup_transform(parent,'base_link',Time());stamp=t.header.stamp.sec+t.header.stamp.nanosec/1e9
                v=t.transform.translation;q=t.transform.rotation;vals=[v.x,v.y,v.z,q.x,q.y,q.z,q.w]
                fresh=stamp>0 and 0<=ros_now-stamp<.5 and all(map(math.isfinite,vals))
                states[k]='received_recently' if fresh else 'stale_or_invalid'
                if fresh:current[k]={'stamp_s':stamp,'xyz_quaternion':vals}
            except Exception:states[k]='unknown'
        snapshot={'mode':a.mode,'monotonic_s':now,'sensors':states,'details':current,'note':'Diagnostic receipt only, not sensor validity or physical readiness. Odometry is not map pose.'}
        fd,temp=tempfile.mkstemp(dir=out.parent,prefix='.telemetry-')
        try:
            with os.fdopen(fd,'w') as f:json.dump(snapshot,f,allow_nan=False)
            os.replace(temp,out)
        finally:
            if os.path.exists(temp):os.unlink(temp)
    n.create_timer(.5,write)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
