import unittest,time,tempfile
from pathlib import Path
from common import fresh,atomic,read,demo_map
from map_markers import blocks
class Tests(unittest.TestCase):
 def test_map(self):
  g={'width':2,'height':2,'resolution':.1,'origin':[0,0,0,0,0,0,1],'data':[0,-1,0,0]}
  _,f,o=blocks(g);self.assertFalse(f);self.assertFalse(o)
  g['data'][1]=100;_,f,o=blocks(g);self.assertFalse(f);self.assertEqual(len(o),1)
 def test_bounded(self):
  _,f,o=blocks(demo_map(),100);self.assertLessEqual(len(f)+len(o),100)
 def test_fresh_monotonic(self):
  s={'valid':True,'monotonic_time':time.monotonic(),'wall_time':0,'position':[0,0,0],'quaternion':[0,0,0,1],'joints':{'a':0.}}
  self.assertTrue(fresh(s));s['monotonic_time']-=2;self.assertFalse(fresh(s))
 def test_atomic_cache(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'s';atomic(p,{'x':1});self.assertEqual(read(p)['x'],1);atomic(p,{'x':2});self.assertEqual(read(p)['x'],2)
