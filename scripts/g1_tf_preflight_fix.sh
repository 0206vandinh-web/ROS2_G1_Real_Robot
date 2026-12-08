#!/usr/bin/env bash
# Update only the offline TF preflight test; never start ROS or hardware.
set -euo pipefail
cd "${1:-$HOME/A3/G1_Real_Robot}"
/usr/bin/python3 - <<'PY'
from pathlib import Path
import ast, os, re, subprocess, tempfile
p=Path('scripts/g1_preflight.sh')
s=p.read_text()
marker='# TF_DIAGNOSTIC_V3'
if marker in s:
    print('TF diagnostic update already installed.'); raise SystemExit(0)
if 'Source backup skipped by operator' not in s or 'ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1' not in s:
    raise SystemExit('Expected safety-updated v2 preflight not found; no changes made.')
old='''    proc=spawn('model_tf',[exe('robot_state_publisher','robot_state_publisher'),'--ros-args','--params-file',str(params),'-r','joint_states:=/preflight/joint_states'])
    pub=n.create_publisher(JointState,'/preflight/joint_states',10); buf=Buffer(); listener=TransformListener(buf,n)
    def tick():
        m=JointState(); m.header.stamp=n.get_clock().now().to_msg(); m.name=[j.get('name') for j in moving]; m.position=[0.0]*len(m.name); pub.publish(m)
    try: require(wait_for(lambda:buf.can_transform('preview/'+base,'preview/'+target,Time()),15,tick),'No preview dynamic TF; see model_tf.log')
    finally:
        stop(proc); n.destroy_publisher(pub); listener.unregister() if hasattr(listener,'unregister') else None
    return f'mode 15 preview ONLY, {base} -> {target}; not real joint mapping' '''.rstrip()
new='''    # TF_DIAGNOSTIC_V3
    from tf2_msgs.msg import TFMessage
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    # Keep the original preview URDF and frame prefix. Use actual TF from RSP,
    # not a fabricated transform. Explicit QoS and topic discovery diagnostics.
    parent=moving[0].find('parent').get('link')
    expected=('preview/'+parent,'preview/'+target)
    diag=out/'model_tf_diagnostics.txt'
    def note(text):
        with diag.open('a') as f: f.write(str(text)+'\\n')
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
        return f'joint_subscribers={pub.get_subscription_count()}, tf_publishers={sub.get_publisher_count()}, tf_static_publishers={sub_static.get_publisher_count()}, process_rc={proc.poll() if proc else None}'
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
    diag.write_text(f'Expected dynamic edge: {expected}; joint={joint.get("name")}; positions={positions}\\n')
    try:
        proc=spawn('model_tf',[exe('robot_state_publisher','robot_state_publisher'),'--ros-args','--params-file',str(params),'-r','joint_states:=/preflight/joint_states'])
        require(wait_for(lambda:(alive() is None and pub.get_subscription_count()>0 and sub.get_publisher_count()>0),25),'TF endpoints not discovered; see model_tf_diagnostics.txt')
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
    return f'mode 15 preview ONLY; {base} -> {target}; two timestamp-matched dynamic TF samples changed with synthetic joint movement; not real joint mapping' '''.rstrip()
if s.count(old)!=1:
    raise SystemExit('Original TF test differs from expected v2; no changes made. Send sed -n \'140,175p\' scripts/g1_preflight.sh output.')
updated=s.replace(old,new,1)
# Validate the embedded Python and shell before atomically replacing.
embedded=updated.split("/usr/bin/python3 - <<'PY' 2>&1 | tee",1)[1].split('\n',1)[1].rsplit('\nPY',1)[0]
ast.parse(embedded)
fd,name=tempfile.mkstemp(prefix='.preflight_tf_',suffix='.sh',dir=p.parent)
try:
    with os.fdopen(fd,'w') as f: f.write(updated)
    os.chmod(name,p.stat().st_mode & 0o777)
    subprocess.run(['bash','-n',name],check=True)
    os.replace(name,p)
finally:
    if os.path.exists(name): os.unlink(name)
print('TF diagnostic update installed. Only scripts/g1_preflight.sh changed. No backup or ROS nodes started.')
PY
