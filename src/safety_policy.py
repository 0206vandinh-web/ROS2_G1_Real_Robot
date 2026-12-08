"""Conservative candidate software interlock; not a safety-rated controller.
All real sensor coordinates/coverage and stopping margins need site validation.
"""
import json
import math

MAX_AGE = 0.5  # existing project watchdog, candidate only
FUTURE_TOL = 0.05


def finite(*values):
    return all(math.isfinite(v) for v in values)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def fresh(stamp, now):
    t = stamp_seconds(stamp)
    return finite(t, now) and t > 0 and -FUTURE_TOL <= now - t <= MAX_AGE


def quaternion_ok(q):
    return finite(q.x, q.y, q.z, q.w) and abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1.) <= .02


def xyz_ok(p):
    return finite(p.x,p.y,p.z)


def load_policy(path):
    with open(path, encoding='utf-8') as f:
        d=json.load(f)
    if not isinstance(d,dict) or d.get('site_validated') is not True:
        raise ValueError('Safety policy locked: actual hardware/site not validated')
    r=d.get('stop_radius_m')
    if type(r) not in (int,float) or not math.isfinite(r) or r<=0:
        raise ValueError('Measured stop radius required')
    if type(d.get('positive_inf_means_clear')) is not bool:
        raise ValueError('Explicit scan no-return semantics required')
    return d


def scan_reason(m, now, policy):
    if m.header.frame_id != 'base_link' or not fresh(m.header.stamp,now):
        return 'scan frame or timestamp invalid'
    a,b,step,lo,hi=m.angle_min,m.angle_max,m.angle_increment,m.range_min,m.range_max
    r=policy['stop_radius_m']
    if not finite(a,b,step,lo,hi) or not 0<step<=math.pi/4 or not 0<=lo<r<=hi:
        return 'scan angular/range metadata invalid'
    count=len(m.ranges)
    if count<8 or abs((b-a)-(count-1)*step)>max(1e-5,step*.1) or count*step<2*math.pi-1e-4 or count*step>2*math.pi+step+1e-4:
        return 'scan lacks full-circle coverage or consistent angles'
    seen=False
    for v in m.ranges:
        if v==math.inf and policy['positive_inf_means_clear']:
            continue
        if not math.isfinite(v) or not lo<=v<=hi:
            return 'scan unknown or out-of-range beam'
        seen=True
        if v<=r:
            return 'obstacle inside candidate stop radius'
    return None if seen else 'scan has no finite returns'


def odom_reason(m, now):
    if m.header.frame_id!='odom' or m.child_frame_id!='base_link' or not fresh(m.header.stamp,now):
        return 'odom frame or timestamp invalid'
    p,q=m.pose.pose.position,m.pose.pose.orientation
    v,w=m.twist.twist.linear,m.twist.twist.angular
    if not (xyz_ok(p) and quaternion_ok(q) and xyz_ok(v) and xyz_ok(w)):
        return 'odom pose/twist invalid'
    return None


def tf_reason(t, now):
    if t.header.frame_id!='odom' or t.child_frame_id!='base_link' or not fresh(t.header.stamp,now):
        return 'odom TF frame or timestamp invalid'
    if not (xyz_ok(t.transform.translation) and quaternion_ok(t.transform.rotation)):
        return 'odom TF values invalid'
    return None
