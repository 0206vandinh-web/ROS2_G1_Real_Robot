import copy,unittest
from integration.g1_robot_api.core import Robot,Fault

class Clock:
    def __init__(self):self.now=100.
    def __call__(self):return self.now
    def advance(self,x):self.now+=x

class Core(unittest.TestCase):
    def setUp(self):
        self.clock=Clock();self.r=Robot(clock=self.clock);self.s=self.r.session
        self.l=self.r.acquire('dispatcher',self.s,10)['lease_id']
    def request(self,tid='nav1',kind='navigate',payload=None,timeout=30):
        return dict(api_version='1.0.0',session_id=self.s,lease_id=self.l,task_id=tid,task_type=kind,timeout_s=timeout,payload=payload or {'map_id':'demo','map_version':'1','frame_id':'map','pose':{'x':2.,'y':3.,'yaw':0.}})
    def assertFault(self,code,f,*args):
        with self.assertRaises(Fault) as c:f(*args)
        self.assertEqual(c.exception.code,code)
    def test_navigate(self):
        t=self.r.submit('dispatcher',self.request());self.assertEqual(t['state'],'running');self.clock.advance(2);self.assertEqual(self.r.get_task('nav1')['state'],'succeeded');self.assertEqual(self.r.status()['pose'],[2.,3.,0.]);self.assertFalse(self.r.status()['physical_motion_authorized'])
    def test_busy(self):
        self.r.submit('dispatcher',self.request());self.assertFault('BUSY',self.r.submit,'dispatcher',self.request('other'))
    def test_lease_conflict(self):self.assertFault('BUSY',self.r.acquire,'operator',self.s,10)
    def test_wrong_owner(self):self.assertFault('NO_LEASE',self.r.submit,'operator',self.request())
    def test_idempotent(self):
        q=self.request();self.r.submit('dispatcher',q);self.clock.advance(2);t=self.r.submit('dispatcher',q);self.assertEqual(t['state'],'succeeded');self.assertFalse(any(k.startswith('_') for k in t));self.assertEqual(len(self.r.tasks),1)
        q['timeout_s']=50;self.assertFault('ID_CONFLICT',self.r.submit,'dispatcher',q)
    def test_pause_resume(self):
        self.r.submit('dispatcher',self.request());self.clock.advance(.3);p=self.r.command('dispatcher',self.s,self.l,'nav1','pause')['progress'];self.clock.advance(2);self.assertEqual(self.r.get_task('nav1')['progress'],p);self.r.command('dispatcher',self.s,self.l,'nav1','resume');self.clock.advance(2);self.assertEqual(self.r.get_task('nav1')['state'],'succeeded')
    def test_cancel(self):
        self.r.submit('dispatcher',self.request());self.assertEqual(self.r.command('dispatcher',self.s,self.l,'nav1','cancel')['state'],'cancelled');self.assertIsNone(self.r.active)
    def test_lease_expire(self):
        self.r.submit('dispatcher',self.request());self.clock.advance(11);self.assertEqual(self.r.get_task('nav1')['reason'],'LEASE_EXPIRED');self.assertTrue(self.r.status()['software_lock']);self.assertFault('NOT_READY',self.r.acquire,'dispatcher',self.s,10)
    def test_heartbeat(self):
        self.clock.advance(8);self.r.heartbeat('dispatcher',self.s,self.l,10);self.clock.advance(3);self.assertEqual(self.r.status()['lease_owner'],'dispatcher')
    def test_timeout(self):
        self.r.submit('dispatcher',self.request(timeout=1));self.clock.advance(1.1);self.assertEqual(self.r.get_task('nav1')['reason'],'TASK_TIMEOUT');self.assertTrue(self.r.blocked)
    def test_disconnect_reconnect(self):
        self.r.submit('dispatcher',self.request());self.r.simulate(self.s,'disconnect');self.assertEqual(self.r.get_task('nav1')['state'],'failed');self.r.simulate(self.s,'reconnect');self.assertTrue(self.r.status()['software_lock']);self.r.simulate(self.s,'clear');self.r.acquire('dispatcher',self.s,5)
    def test_obstacle(self):
        self.r.submit('dispatcher',self.request());self.r.simulate(self.s,'obstacle');self.assertEqual(self.r.get_task('nav1')['reason'],'OBSTACLE');self.assertIsNone(self.r.owner)
    def test_stop(self):
        self.r.submit('dispatcher',self.request());self.assertFalse(self.r.stop(self.s)['physical_stop_confirmed']);self.assertTrue(self.r.blocked)
    def test_bad_target(self):
        for p in [{'x':float('nan'),'y':1,'yaw':0},{'x':0,'y':0,'yaw':0},{'x':1,'y':2,'yaw':9},{'x':True,'y':1,'yaw':0}]:
            q=self.request();q['payload']['pose']=p
            with self.assertRaises(Fault):self.r.submit('dispatcher',q)
    def test_wrong_map(self):
        q=self.request();q['payload']['map_version']='2';self.assertFault('MAP_MISMATCH',self.r.submit,'dispatcher',q)
    def test_map_version(self):
        self.r.map_command('dispatcher',self.s,self.l,'start');self.assertFault('BUSY',self.r.submit,'dispatcher',self.request());self.r.map_command('dispatcher',self.s,self.l,'stop');self.r.map_command('dispatcher',self.s,self.l,'save','hall','v2');self.r.map_command('dispatcher',self.s,self.l,'load','hall','v2');self.assertEqual(self.r.status()['map_id'],'hall');self.assertTrue(self.r.get_map('hall','v2')['synthetic']);self.assertFault('ID_CONFLICT',self.r.map_command,'dispatcher',self.s,self.l,'save','hall','v2')
    def test_persistent_mock_map(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from integration.g1_robot_api.map_store import MapStore
        with TemporaryDirectory() as d:
            db=Path(d)/'maps.sqlite3';r=Robot(store=MapStore(db,'mock'));l=r.acquire('dispatcher',r.session)['lease_id'];r.map_command('dispatcher',r.session,l,'save','hall','v2')
            new=Robot(store=MapStore(db,'mock'));self.assertEqual(new.get_map('hall','v2')['synthetic'],True);self.assertTrue(new.status()['software_lock']);self.assertNotEqual(r.session,new.session)
            other=Robot('offline',store=MapStore(db,'offline'));self.assertFault('NOT_FOUND',other.get_map,'hall','v2')
    def test_action_whitelist(self):
        self.assertFault('INVALID_ACTION',self.r.submit,'dispatcher',self.request(kind='action',payload={'action_id':'arbitrary'}));self.r.submit('dispatcher',self.request(kind='action',payload={'action_id':'wave'}));self.clock.advance(2);self.assertEqual(self.r.get_task('nav1')['state'],'succeeded')
    def test_patrol(self):
        p={'map_id':'demo','map_version':'1','frame_id':'map','poses':[{'x':2.,'y':2.,'yaw':0.},{'x':3.,'y':3.,'yaw':1.}]};self.r.submit('dispatcher',self.request(kind='patrol',payload=p));self.clock.advance(4);self.assertEqual(self.r.get_task('nav1')['state'],'succeeded')
    def test_restart(self):
        new=Robot();self.assertTrue(new.status()['software_lock']);self.assertFault('STALE_SESSION',new.acquire,'dispatcher',self.s,10)
    def test_real_locked(self):
        r=Robot('real-readonly');self.assertIsNone(r.status()['online']);self.assertIsNone(r.status()['pose']);self.assertFault('REAL_LOCKED',r.acquire,'operator',r.session,10);self.assertFault('REAL_LOCKED',r.stop,r.session)
    def test_offline_backend_missing(self):
        r=Robot('offline');l=r.acquire('dispatcher',r.session)['lease_id'];q=self.request();q.update(session_id=r.session,lease_id=l);self.assertFault('BACKEND_UNAVAILABLE',r.submit,'dispatcher',q)
    def test_offline_backend_cancel_uncertain(self):
        class Backend:
            def start(self,p):pass
            def poll(self):return None,0
            def cancel(self):return 4,0
        r=Robot('offline',backend=Backend());l=r.acquire('dispatcher',r.session)['lease_id'];q=self.request();q.update(session_id=r.session,lease_id=l);r.submit('dispatcher',q);t=r.command('dispatcher',r.session,l,'nav1','cancel');self.assertEqual(t['reason'],'CANCEL_UNCERTAIN');self.assertTrue(r.blocked)

if __name__=='__main__':unittest.main()
