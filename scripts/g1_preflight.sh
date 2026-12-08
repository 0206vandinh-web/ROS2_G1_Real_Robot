#!/usr/bin/env bash
# G1 offline pre-arrival checks v2. No real SDK executable or hardware driver is started.
set -eo pipefail
cd "$HOME/A3/G1_Real_Robot"
if [[ ${1:-} != --robot-disconnected ]]; then
  echo 'Disconnect robot, stop existing ROS tests, then run with --robot-disconnected.'; exit 2
fi
source scripts/env_full.sh offline
[[ ${ROS_DISTRO:-} == humble && ${ROS_LOCALHOST_ONLY:-} == 1 && -z ${G1_REAL_NIC:-} ]] || { echo 'Offline environment check failed'; exit 2; }
# Separate ROS graph from the project's normal offline domain (67).
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex><Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
export PYTHONUNBUFFERED=1
STAMP=$(date +%Y%m%d_%H%M%S)
export PREFLIGHT_DIR="$PWD/logs/preflight_$STAMP"
mkdir -p "$PREFLIGHT_DIR"
echo "Reports: $PREFLIGHT_DIR"
# Small source/config backup and dependency inventory, not a full WSL backup.
{
  date -Is
  uname -a
  git rev-parse HEAD || true
  git status --short || true
  for d in vendor/unitree_sdk2 vendor/unitree_ros2 vendor/Livox-SDK2 vendor/livox_ws/src/livox_ros_driver2; do
    echo "=== $d ==="
    if [[ -e "$d/.git" ]]; then
      git -C "$d" rev-parse HEAD 2>/dev/null || true
      git -C "$d" status --short 2>/dev/null || true
    else echo "No vendor Git metadata (ZIP or copied source)"; fi
  done
  dpkg-query -W 'ros-humble-*' 2>/dev/null || true
  sha256sum build/g1_probe build/g1_velocity_worker
} > "$PREFLIGHT_DIR/versions.txt" 2>&1
ip -br addr > "$PREFLIGHT_DIR/network.txt"
ip route >> "$PREFLIGHT_DIR/network.txt"
if command -v wslinfo >/dev/null; then wslinfo --networking-mode >> "$PREFLIGHT_DIR/network.txt" 2>&1 || true; fi
if [[ ${G1_PREFLIGHT_NO_BACKUP:-0} == 1 ]]; then
  echo 'Source backup skipped by operator; test logs retained.'
else
  BACKUP="$PREFLIGHT_DIR/project_source_backup.tar.gz"
  tar --exclude='__pycache__' -czf "$BACKUP" README.md .gitignore CMakeLists.txt src scripts config
  if [[ -d '/mnt/d/A VAM' ]]; then
    DEST="/mnt/d/A VAM/G1_Preflight_Backup/$STAMP"
    if mkdir -p "$DEST" && cp "$BACKUP" "$PREFLIGHT_DIR/versions.txt" "$DEST/"; then echo "Source backup: $DEST"; else echo 'WARNING: D drive backup copy failed; local archive retained'; fi
  else echo 'WARNING: D drive not mounted; local archive retained'; fi
fi
/usr/bin/python3 - <<'PY' 2>&1 | tee "$PREFLIGHT_DIR/report.txt"
import os, sys, time, math, signal, subprocess, ast, json, re, struct, shutil
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionServer
from rclpy.time import Time
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import PointCloud2, PointField, LaserScan, JointState
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from lifecycle_msgs.srv import GetState
root=Path.cwd(); out=Path(os.environ['PREFLIGHT_DIR']); model=root/'vendor/unitree_ros/robots/g1_description'
results=[]; children=[]
def check(name, fn):
    try:
        detail=fn(); print('[PASS]',name,detail or ''); results.append((name,True))
    except Exception as e:
        print('[FAIL]',name,repr(e)); results.append((name,False))
def require(x,msg):
    if not x: raise RuntimeError(msg)
def cmd(args, **kw):
    p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=kw.pop('timeout',30),**kw)
    if p.returncode: raise RuntimeError(f'{args}: {p.stdout[-2000:]}')
    return p.stdout
def spawn(label,args):
    f=(out/(label+'.log')).open('w'); p=subprocess.Popen(args,stdout=f,stderr=subprocess.STDOUT,start_new_session=True); children.append((p,f)); return p
def stop(p):
    if p.poll() is None:
        for sig,wait in [(signal.SIGINT,4),(signal.SIGTERM,3),(signal.SIGKILL,2)]:
            try: os.killpg(p.pid,sig); p.wait(timeout=wait); break
            except ProcessLookupError: break
            except subprocess.TimeoutExpired: pass

def wait_for(pred,seconds=12,tick=None):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        if tick: tick()
        rclpy.spin_once(n,timeout_sec=.05)
        if pred(): return True
        time.sleep(.03)
    return False

def exe(pkg, name): return str(Path(get_package_prefix(pkg))/'lib'/pkg/name)

def static():
    packages='unitree_api unitree_go unitree_hg livox_ros_driver2 realsense2_camera realsense2_camera_msgs realsense2_description slam_toolbox pointcloud_to_laserscan robot_localization robot_state_publisher joint_state_publisher joint_state_publisher_gui nav2_bringup nav2_amcl nav2_map_server nav2_collision_monitor nav2_simple_commander tf2_ros tf2_tools tf2_sensor_msgs pcl_ros pcl_conversions rviz2 xacro rosbag2'.split()
    for p in packages: get_package_prefix(p)
    for name in ['g1_probe','g1_velocity_worker']:
        path=root/'build'/name; require(os.access(path,os.X_OK),str(path))
        env=dict(os.environ); env['LD_LIBRARY_PATH']=str(root/'vendor/unitree_sdk2/thirdparty/lib'/os.uname().machine)
        text=cmd(['ldd',str(path)],env=env); (out/(name+'_ldd.txt')).write_text(text); require('not found' not in text,text)
    for f in (root/'src').glob('*.py'): ast.parse(f.read_text(),filename=str(f))
    for f in (root/'scripts').glob('*.sh'): cmd(['bash','-n',str(f)])
    c=json.loads((root/'config/MID360_real.json').read_text()); require(c['lidar_summary_info']['lidar_type']==8,'Not MID360 candidate')
    for f in ['nav2_real_candidate.yaml','waypoints.yaml']: require(isinstance(yaml.safe_load((root/'config'/f).read_text()),dict),f)
    nav=yaml.safe_load((root/'config/nav2_real_candidate.yaml').read_text()); require(nav['amcl']['ros__parameters']['scan_topic']=='/scan','AMCL scan topic'); require(nav['amcl']['ros__parameters']['base_frame_id']=='base_link','AMCL base frame'); require(nav['amcl']['ros__parameters']['odom_frame_id']=='odom','AMCL odom frame')
    return f'{len(packages)} packages; binaries, JSON/YAML and syntax OK (candidate values not calibrated)'

def mesh_path(uri, base):
    if uri.startswith('file://'): return Path(uri[7:])
    if uri.startswith('package://'):
        pkg,_,rel=uri[10:].partition('/')
        if pkg=='g1_description': return model/rel
        if pkg=='unitree_ros': return model.parent.parent/rel
        return Path(get_package_share_directory(pkg))/rel
    direct=base/uri
    # Official standalone Inspire hand fragments refer to the shared G1 meshes.
    # Resolve only this known layout; do not mask broken paths elsewhere.
    if (not direct.exists() and base.resolve()==(model/'inspire_hand').resolve()
            and uri.startswith('meshes/') and '..' not in Path(uri).parts):
        shared=model/uri
        if shared.is_file(): return shared
    return direct

def models():
    paths=sorted(model.rglob('*.urdf')); require(paths,'No URDFs')
    missing=[]; shared_refs=[]
    for p in paths:
        tree=ET.parse(p)
        for m in tree.iter('mesh'):
            u=m.get('filename');
            if not u: continue
            try:
                target=mesh_path(u,p.parent)
                if p.parent==model/'inspire_hand' and u.startswith('meshes/') and target==model/u:
                    shared_refs.append(f'{p.relative_to(model)}: {u} -> {target.relative_to(model)}')
                if not target.is_file() or target.stat().st_size==0: missing.append(f'{p.name}: {u}'); continue
                with target.open('rb') as f:
                    if f.read(60).startswith(b'version https://git-lfs.github.com/spec/v1'): missing.append(f'{p.name}: LFS pointer {u}')
            except Exception as e: missing.append(f'{p.name}: {u}: {e}')
    (out/'mesh_shared_refs.txt').write_text('\n'.join(shared_refs))
    (out/'mesh_issues.txt').write_text('\n'.join(missing)); require(not missing,f'{len(missing)} missing/invalid mesh references; see mesh_issues.txt')
    return f'{len(paths)} URDF XML files; mesh resources checked ({len(shared_refs)} shared hand references resolved; standalone hand URDFs not launched)'

def model_tf():
    p=model/'g1_29dof_mode_15.urdf'; tree=ET.parse(p); rob=tree.getroot()
    for m in tree.iter('mesh'):
        if m.get('filename'): m.set('filename',mesh_path(m.get('filename'),p.parent).resolve().as_uri())
    preview=out/'PREVIEW_ONLY_g1_mode15.urdf'; tree.write(preview,encoding='unicode')
    if shutil.which('check_urdf'): (out/'check_urdf.txt').write_text(cmd(['check_urdf',str(preview)]))
    joints=rob.findall('joint'); links={x.get('name') for x in rob.findall('link')}; child={j.find('child').get('link') for j in joints}; roots=links-child; require(len(roots)==1,'URDF root not unique')
    base=next(iter(roots)); (out/'PREVIEW_ONLY_fixed_frame.txt').write_text('preview/'+base+'\n'); moving=[j for j in joints if j.get('type') not in ('fixed','floating','planar') and j.find('mimic') is None]; require(moving,'No movable joints'); target=moving[0].find('child').get('link')
    params=out/'PREVIEW_ONLY_rsp.yaml'; params.write_text(yaml.safe_dump({'robot_state_publisher':{'ros__parameters':{'robot_description':preview.read_text(),'use_sim_time':False,'frame_prefix':'preview/'}}}))
    # TF_DIAGNOSTIC_V3
    from tf2_msgs.msg import TFMessage
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    # Keep the original preview URDF and frame prefix. Use actual TF from RSP,
    # not a fabricated transform. Explicit QoS and topic discovery diagnostics.
    parent=moving[0].find('parent').get('link')
    expected=('preview/'+parent,'preview/'+target)
    diag=out/'model_tf_diagnostics.txt'
    def note(text):
        with diag.open('a') as f: f.write(str(text)+'\n')
    buf=Buffer(); stats={'dynamic_messages':0,'static_messages':0,'target_messages':0,'joint_states_sent':0}; seen=set(); received={}; errors=[]
    def stamp_ns(stamp): return int(stamp.sec)*1000000000+int(stamp.nanosec)
    def dyn(msg):
        stats['dynamic_messages']+=1
        for t in msg.transforms:
            pair=(t.header.frame_id,t.child_frame_id); seen.add(pair)
            try: buf.set_transform(t,'preview_rsp')
            except Exception as e: errors.append(str(e))
            if pair==expected:
                stats['target_messages']+=1; received[stamp_ns(t.header.stamp)]=t
    def stat(msg):
        stats['static_messages']+=1
        for t in msg.transforms:
            seen.add((t.header.frame_id,t.child_frame_id))
            try: buf.set_transform_static(t,'preview_rsp')
            except Exception as e: errors.append(str(e))
    qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
    static_qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub=n.create_publisher(JointState,'/preflight/joint_states',10)
    sub=n.create_subscription(TFMessage,'/tf',dyn,qos)
    sub_static=n.create_subscription(TFMessage,'/tf_static',stat,static_qos)
    proc=None; sent={}; next_send=0.; phase=0; samples={}
    def endpoints():
        return f'joint_subscribers={pub.get_subscription_count()}, tf_publishers={n.count_publishers("/tf")}, tf_static_publishers={n.count_publishers("/tf_static")}, process_rc={proc.poll() if proc else None}'
    def alive():
        require(proc.poll() is None,f'Robot state publisher exited: {proc.returncode}')
    def tick():
        nonlocal next_send
        alive()
        if time.monotonic()<next_send: return
        next_send=time.monotonic()+.12
        m=JointState(); m.header.stamp=n.get_clock().now().to_msg(); m.name=[j.get('name') for j in moving]; m.position=[0.0]*len(m.name); m.position[0]=positions[phase]
        sent[stamp_ns(m.header.stamp)]=phase; pub.publish(m); stats['joint_states_sent']+=1
    def sample():
        for k,t in list(received.items()):
            if sent.get(k)!=phase: continue
            tr=t.transform.translation; q=t.transform.rotation
            v=(tr.x,tr.y,tr.z,q.x,q.y,q.z,q.w)
            require(all(math.isfinite(x) for x in v) and abs(sum(x*x for x in v[3:])-1.)<.02,'Invalid preview transform')
            if buf.can_transform('preview/'+base,'preview/'+target,Time()): samples[phase]=v; return True
        return False
    # Pick two in-limit positions for the official preview joint. Only mock motion.
    joint=moving[0]; limit=joint.find('limit')
    if joint.get('type')=='continuous': positions=(0.,.1)
    else:
        require(limit is not None,'Preview joint limit missing')
        lo=float(limit.get('lower')); hi=float(limit.get('upper'))
        require(math.isfinite(lo) and math.isfinite(hi) and hi-lo>1e-5,'Invalid preview joint limits')
        a=min(max(0.,lo),hi); b=min(a+.1,hi) if hi-a>1e-5 else max(a-.1,lo); positions=(a,b)
    diag.write_text(f'Expected dynamic edge: {expected}; joint={joint.get("name")}; positions={positions}\n')
    try:
        proc=spawn('model_tf',[exe('robot_state_publisher','robot_state_publisher'),'--ros-args','--params-file',str(params),'-r','joint_states:=/preflight/joint_states'])
        require(wait_for(lambda:(alive() is None and pub.get_subscription_count()>0 and n.count_publishers("/tf")>0),25),'TF endpoints not discovered; see model_tf_diagnostics.txt')
        note('Discovery OK: '+endpoints())
        for phase in (0,1):
            next_send=0.
            require(wait_for(sample,25,tick),f'No matching dynamic TF at phase {phase}; see model_tf_diagnostics.txt')
            note(f'Phase {phase} observed: {samples[phase]}')
        a,b=samples[0],samples[1]
        translation=math.sqrt(sum((x-y)**2 for x,y in zip(a[:3],b[:3])))
        rotation=2*math.acos(min(1.,abs(sum(x*y for x,y in zip(a[3:],b[3:])))))
        require(max(translation,rotation)>1e-5,'TF did not change with synthetic joint movement')
        note(f'Observed TF change: translation={translation}, rotation={rotation}')
    finally:
        note(endpoints()); note(stats); note('Observed edges: '+repr(sorted(seen))); note('TF buffer errors: '+repr(errors[:20]))
        if proc is not None: stop(proc)
        n.destroy_subscription(sub); n.destroy_subscription(sub_static); n.destroy_publisher(pub)
    return f'mode 15 preview ONLY; {base} -> {target}; two timestamp-matched dynamic TF samples changed with synthetic joint movement; not real joint mapping'

def cloud_scan():
    proc=spawn('cloud_scan',[exe('pointcloud_to_laserscan','pointcloud_to_laserscan_node'),'--ros-args','-r','cloud_in:=/preflight/cloud','-r','scan:=/preflight/scan','-p','min_height:=-0.2','-p','max_height:=0.2','-p','range_min:=0.1','-p','range_max:=5.0','-p','angle_min:=-1.57','-p','angle_max:=1.57','-p','angle_increment:=0.01'])
    pub=n.create_publisher(PointCloud2,'/preflight/cloud',qos_profile_sensor_data); got=[]; sub=n.create_subscription(LaserScan,'/preflight/scan',lambda m:got.append(m),qos_profile_sensor_data)
    def tick():
        m=PointCloud2(); m.header.frame_id='preflight_cloud'; m.header.stamp=n.get_clock().now().to_msg(); m.height=1;m.width=2;m.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate('xyz')];m.is_bigendian=False;m.point_step=12;m.row_step=24;m.is_dense=True;m.data=struct.pack('<ffffff',2.,0.,0.,1.,0.,1.);pub.publish(m)
    def ok():
        if not got: return False
        vals=[v for v in got[-1].ranges if math.isfinite(v) and v<=5.0]
        return got[-1].header.frame_id=='preflight_cloud' and bool(vals) and abs(min(vals)-2)<.03
    try: require(wait_for(ok,20,tick),'Expected 2m return and 1m high point rejected; see cloud_scan.log')
    finally: n.destroy_subscription(sub);n.destroy_publisher(pub);stop(proc)
    return 'Synthetic cloud: 2m kept, high 1m point filtered; not real sensor calibration'

def bridge():
    proc=spawn('bridge',[sys.executable,str(root/'src/velocity_bridge.py')]); log=out/'bridge.log'; pub=n.create_publisher(Twist,'/cmd_vel',10); cli=n.create_client(SetBool,'/g1/enable_motion')
    def has(s): return s in log.read_text(errors='replace')
    try:
        require(wait_for(lambda:has('DRY RUN: no hardware commands') and cli.service_is_ready(),15),'Dry run not ready')
        f=cli.call_async(SetBool.Request(data=True)); require(wait_for(f.done,5) and not f.result().success,'Dry run accepted arm request')
        def send(x,y,z):
            t=Twist();t.linear.x=float(x);t.linear.y=float(y);t.angular.z=float(z);pub.publish(t)
        count=log.read_text().count('(0.15, 0.0, 0.25)'); require(wait_for(lambda:log.read_text().count('(0.15, 0.0, 0.25)')>count,8,lambda:send(.2,.4,.8)),'Positive limits not observed')
        count=log.read_text().count('(-0.1, 0.0, -0.25)'); require(wait_for(lambda:log.read_text().count('(-0.1, 0.0, -0.25)')>count,8,lambda:send(-.3,.4,-.8)),'Negative limits not observed')
        count=log.read_text().count('(0.0, 0.0, 0.0)'); require(wait_for(lambda:log.read_text().count('(0.0, 0.0, 0.0)')>count,5),'Timeout zero not observed')
        count=log.read_text().count('(0.15, 0.0, 0.25)'); require(wait_for(lambda:log.read_text().count('(0.15, 0.0, 0.25)')>count,5,lambda:send(.2,0.,.8)),'Fresh positive command missing')
        count=log.read_text().count('(0.0, 0.0, 0.0)'); send(float('nan'),0.,0.); require(wait_for(lambda:has('DISARMED: invalid velocity'),5,lambda:send(float('nan'),0.,0.)),'NaN rejection not observed'); require(wait_for(lambda:log.read_text().count('(0.0, 0.0, 0.0)')>count,5),'NaN did not return output to zero')
    finally: n.destroy_client(cli);n.destroy_publisher(pub);stop(proc)
    return 'Dry-run arm rejected; +/- limits, lateral zero, timeout zero and NaN rejection observed'

def patrol_mock():
    scan=n.create_publisher(LaserScan,'/scan',qos_profile_sensor_data); odom=n.create_publisher(Odometry,'/odom',qos_profile_sensor_data); tf=TransformBroadcaster(n); goals=[]
    def execute(h):
        goals.append((h.request.pose.pose.position.x,h.request.pose.pose.position.y)); h.succeed(); return NavigateToPose.Result()
    action=ActionServer(n,NavigateToPose,'/navigate_to_pose',execute_callback=execute)
    route=out/'MOCK_ONLY_waypoints.yaml'; route.write_text(yaml.safe_dump({'waypoints':[[0.,0.,0.],[1.,0.,0.]]}))
    proc=spawn('patrol_mock',[sys.executable,str(root/'src/patrol.py'),str(route),'--confirm-site-validated'])
    def tick():
        stamp=n.get_clock().now().to_msg(); s=LaserScan();s.header.frame_id='base_link';s.header.stamp=stamp;s.angle_min=-.1;s.angle_max=.1;s.angle_increment=.1;s.range_min=.1;s.range_max=5.;s.ranges=[2.,2.,2.];scan.publish(s)
        o=Odometry();o.header.frame_id='odom';o.child_frame_id='base_link';o.header.stamp=stamp;o.pose.pose.orientation.w=1.;odom.publish(o)
        ts=[]
        for a,b in [('map','odom'),('odom','base_link')]:
            t=TransformStamped();t.header.frame_id=a;t.child_frame_id=b;t.header.stamp=stamp;t.transform.rotation.w=1.;ts.append(t)
        tf.sendTransform(ts)
    try: require(wait_for(lambda:proc.poll() is not None,45,tick),'Mock patrol timeout');require(proc.returncode==0 and goals==[(0.,0.),(1.,0.)],'Mock goals failed; see patrol_mock.log')
    finally:
        stop(proc);action.destroy();n.destroy_publisher(scan);n.destroy_publisher(odom)
    return 'Two goals accepted by mock action server ONLY; no real navigation or velocity output'

def launch_checks():
    for pkg,launch in [('slam_toolbox','online_async_launch.py'),('nav2_bringup','bringup_launch.py')]:
        (out/(pkg+'_launch_args.txt')).write_text(cmd(['ros2','launch',pkg,launch,'--show-args'],timeout=40))
    return 'SLAM/Nav2 launch descriptions load; no mapping or planner result asserted'

def nav2_smoke():
    # No real map, no autostart, no motion bridge. Only check lifecycle service discovery.
    pgm=out/'MOCK_ONLY_map.pgm';pgm.write_bytes(b'P5\n40 40\n255\n'+bytes([254])*1600)
    mp=out/'MOCK_ONLY_map.yaml';mp.write_text(yaml.safe_dump({'image':pgm.name,'mode':'trinary','resolution':.1,'origin':[-2.,-2.,0.],'negate':0,'occupied_thresh':.65,'free_thresh':.196}))
    proc=spawn('nav2_smoke',['ros2','launch','nav2_bringup','bringup_launch.py','use_sim_time:=False','slam:=False','autostart:=False','use_composition:=False',f'map:={mp}',f'params_file:={root}/config/nav2_real_candidate.yaml'])
    clients=[n.create_client(GetState,f'/{s}/get_state') for s in ['map_server','amcl','controller_server','planner_server','bt_navigator']]
    try:
        require(wait_for(lambda:all(c.service_is_ready() for c in clients),45),'Lifecycle services missing; see nav2_smoke.log')
        fs=[c.call_async(GetState.Request()) for c in clients];require(wait_for(lambda:all(f.done() for f in fs),10),'Lifecycle state reply missing')
        states=[f.result().current_state.label for f in fs]; require(all(s=='unconfigured' for s in states),f'Unexpected lifecycle states: {states}')
    finally:
        for c in clients:n.destroy_client(c)
        stop(proc)
    return 'Five Nav2 lifecycle services respond; autostart=False; NOT a planning or activation test'

rclpy.init(); n=Node('g1_preflight_checker')
try:
    # Refuse if any other process is already using our dedicated test domain.
    end=time.monotonic()+2.5
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
    require(all(name==n.get_name() for name,ns in n.get_node_names_and_namespaces()),'Domain 87 in use: stop other nodes before running')
    for name,fn in [('Dependencies and static configuration',static),('URDF and mesh integrity',models),('Robot preview TF',model_tf),('Synthetic cloud conversion',cloud_scan),('Velocity adapter dry run',bridge),('Patrol mock action',patrol_mock),('SLAM/Nav2 launch arguments',launch_checks),('Nav2 inactive startup',nav2_smoke)]:check(name,fn)
finally:
    for p,f in reversed(children):stop(p);f.close()
    n.destroy_node();rclpy.try_shutdown()
print('\nSUMMARY:',sum(v for _,v in results),'/',len(results),'PASS')
print('NOT HARDWARE VALIDATION. Mock data only. No real SDK process was started.')
sys.exit(0 if all(v for _,v in results) else 1)
PY
