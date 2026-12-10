import unittest
from diagnose import Stream
class Tests(unittest.TestCase):
 def test_advance(self):
  s=Stream()
  for i in range(3):s.add(100+i*.1,10+i*.1,True,'map')
  self.assertTrue(s.report(10.3,100.3,.5)['ok'])
  self.assertFalse(s.report(11,101,.5)['ok'])
 def test_frozen(self):
  s=Stream()
  for i in range(10):s.add(100,10+i*.01,True,'map')
  self.assertFalse(s.report(10.1,100.1,.5)['ok'])
 def test_rollback(self):
  s=Stream()
  for t in (100,101,102,101,103):s.add(t,10,True,'map')
  self.assertFalse(s.report(10,103,.5)['ok'])
