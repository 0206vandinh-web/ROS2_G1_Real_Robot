import math,tempfile,time,unittest
from pathlib import Path
from common import Model,ROUTE,route_sample,demo_state,map_boxes,demo_map,atomic,read,fresh,compose,rpy_q
from gazebo_view import make_world
URDF='''<robot name="test"><link name="pelvis"><visual><geometry><box size="1 1 1"/></geometry></visual></link><link name="arm"><visual><geometry><box size="0.1 0.1 1"/></geometry></visual></link><joint name="right_elbow_joint" type="revolute"><parent link="pelvis"/><child link="arm"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-2" upper="2"/></joint></robot>'''
class Tests(unittest.TestCase):
 def setUp(self):
    self.t=tempfile.TemporaryDirectory(); self.p=Path(self.t.name); (self.p/'r.urdf').write_text(URDF); self.m=Model(self.p/'r.urdf')
 def tearDown(self): self.t.cleanup()
 def test_fk(self):
    v=self.m.fk([0,0,0],rpy_q(0,0,math.pi/2),{'right_elbow_joint':math.pi/2}); self.assertAlmostEqual(v['arm'][0][1],1); self.assertAlmostEqual(abs(v['arm'][1][2]),1)
 def test_route(self):
    p,q,n,total=route_sample(ROUTE,1000); self.assertEqual(n,4); self.assertEqual(p[:2],ROUTE[-1]); self.assertGreater(total,0)
 def test_demo(self):
    a=demo_state(self.m,1,[]); b=demo_state(self.m,100,[]); self.assertNotEqual(a['joints'],b['joints']); self.assertEqual(b['progress'],100); self.assertTrue(fresh(a)); a['wall_time']-=2; self.assertFalse(fresh(a))
 def test_map(self):
    g=demo_map(); boxes=map_boxes(g); self.assertEqual(len(boxes),6); g['origin']=[2,3,0,*rpy_q(0,0,math.pi/2)]; self.assertEqual(len(map_boxes(g)),6)
 def test_atomic(self):
    p=self.p/'a.json'; atomic(p,{'x':1}); self.assertEqual(read(p),{'x':1})
 def test_world(self):
    s=demo_state(self.m,0,[]); v=make_world(self.m,s,self.p,self.p/'test.so'); self.assertEqual(len(v),2); import xml.etree.ElementTree as E; root=E.parse(self.p/'twin.world'); self.assertEqual(len(root.findall('.//model[@name="twin_link_0"]')),1)
if __name__=='__main__': unittest.main()
