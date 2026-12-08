#!/usr/bin/env python3
"""Synthetic unit tests only; no ROS, hardware, SDK or real calibration."""
import json, math, sys, tempfile, unittest
from pathlib import Path
from types import SimpleNamespace as N
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from safety_policy import fresh, load_policy, scan_reason, odom_reason, tf_reason

NOW=100.
POLICY={'stop_radius_m':.8,'positive_inf_means_clear':False}  # synthetic only

def stamp(t=NOW):
    return N(sec=int(t),nanosec=round((t-int(t))*1e9))
def header(frame,t=NOW):return N(frame_id=frame,stamp=stamp(t))
def vec():return N(x=0.,y=0.,z=0.)
def quat():return N(x=0.,y=0.,z=0.,w=1.)
def scan():return N(header=header('base_link'),angle_min=-math.pi,angle_max=math.pi-math.pi/8,angle_increment=math.pi/8,range_min=.1,range_max=5.,ranges=[2.]*16)
def odom():return N(header=header('odom'),child_frame_id='base_link',pose=N(pose=N(position=vec(),orientation=quat())),twist=N(twist=N(linear=vec(),angular=vec())))
def tf():return N(header=header('odom'),child_frame_id='base_link',transform=N(translation=vec(),rotation=quat()))

class Safety(unittest.TestCase):
    def test_default_lock(self):
        with self.assertRaises(ValueError):load_policy(Path(__file__).resolve().parents[1]/'config/safety_candidate.json')
    def test_incomplete_policy(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'p.json';p.write_text(json.dumps({'site_validated':True,'stop_radius_m':None,'positive_inf_means_clear':False}))
            with self.assertRaises(ValueError):load_policy(p)
    def test_stamp(self):
        for t in (0.,99.49,100.06):self.assertFalse(fresh(stamp(t),NOW))
        self.assertTrue(fresh(stamp(99.6),NOW))
    def test_scan_clear(self):self.assertIsNone(scan_reason(scan(),NOW,POLICY))
    def test_obstacle_each_direction(self):
        for i in range(16):
            m=scan();m.ranges[i]=.8;self.assertIsNotNone(scan_reason(m,NOW,POLICY))
    def test_scan_stale(self):
        m=scan();m.header.stamp=stamp(98);self.assertIsNotNone(scan_reason(m,NOW,POLICY))
    def test_scan_frame(self):
        m=scan();m.header.frame_id='lidar';self.assertIsNotNone(scan_reason(m,NOW,POLICY))
    def test_scan_partial(self):
        m=scan();m.ranges=m.ranges[:8];m.angle_max=m.angle_min+7*m.angle_increment;self.assertIsNotNone(scan_reason(m,NOW,POLICY))
    def test_scan_bad_metadata(self):
        m=scan();m.angle_max=math.nan;self.assertIsNotNone(scan_reason(m,NOW,POLICY))
    def test_scan_bad_ranges(self):
        for v in (math.nan,-math.inf,math.inf,.01,6.):
            m=scan();m.ranges[0]=v;self.assertIsNotNone(scan_reason(m,NOW,POLICY))
    def test_scan_no_return(self):
        m=scan();m.ranges[0]=math.inf;p=dict(POLICY,positive_inf_means_clear=True);self.assertIsNone(scan_reason(m,NOW,p));m.ranges=[math.inf]*16;self.assertIsNotNone(scan_reason(m,NOW,p))
    def test_odom_clear(self):self.assertIsNone(odom_reason(odom(),NOW))
    def test_odom_stale(self):
        m=odom();m.header.stamp=stamp(90.);self.assertIsNotNone(odom_reason(m,NOW))
    def test_odom_invalid_pose(self):
        m=odom();m.pose.pose.orientation.w=0.;self.assertIsNotNone(odom_reason(m,NOW))
    def test_odom_invalid_twist(self):
        m=odom();m.twist.twist.linear.x=math.nan;self.assertIsNotNone(odom_reason(m,NOW))
    def test_odom_frame(self):
        m=odom();m.child_frame_id='pelvis';self.assertIsNotNone(odom_reason(m,NOW))
    def test_tf_clear(self):self.assertIsNone(tf_reason(tf(),NOW))
    def test_tf_stale(self):
        m=tf();m.header.stamp=stamp(99.);self.assertIsNotNone(tf_reason(m,NOW))
    def test_tf_invalid(self):
        m=tf();m.transform.translation.x=math.inf;self.assertIsNotNone(tf_reason(m,NOW))

if __name__=='__main__':unittest.main(verbosity=2)
