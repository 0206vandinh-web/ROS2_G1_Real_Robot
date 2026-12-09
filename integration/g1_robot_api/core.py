"""Local integration candidate. No motor, DDS publishing, or physical authorization here."""
import copy
import math
import re
import threading
import time
import uuid
from datetime import datetime, timezone

VERSION = '1.0.0'
TERMINAL = {'succeeded', 'failed', 'cancelled'}
ID = re.compile(r'^[A-Za-z0-9_-]{1,64}$')
ACTIONS = {'wave', 'greet'}  # Mock labels, NOT vendor action IDs.


def utc():
    return datetime.now(timezone.utc).isoformat()


class Fault(Exception):
    def __init__(self, code, message, status=409):
        self.code, self.message, self.status = code, message, status
        super().__init__(message)


def need(condition, code, message, status=409):
    if not condition:
        raise Fault(code, message, status)


def identifier(v):
    return isinstance(v, str) and ID.fullmatch(v) is not None


def number(v):
    try:
        return type(v) in (int, float) and math.isfinite(v)
    except OverflowError:
        return False


def sample_map(mid='demo', version='1'):
    # Synthetic free rectangle, surrounded by occupied cells. Not a real map.
    width, height = 20, 20
    return {'map_id': mid, 'map_version': version, 'frame_id': 'map',
            'resolution_m': 0.5, 'origin': [0., 0., 0.], 'width': width,
            'height': height, 'data': [100 if x in (0, width-1) or y in (0, height-1) else 0
                                       for y in range(height) for x in range(width)],
            'synthetic': True}


class Robot:
    def __init__(self, mode='mock', clock=time.monotonic, session=None, backend=None, store=None):
        need(mode in {'mock', 'offline', 'real-readonly'}, 'INVALID_MODE', 'Unsupported mode', 400)
        self.mode, self.clock = mode, clock
        self.session = session or uuid.uuid4().hex
        self.lock = threading.RLock()
        self.owner = None
        self.lease = None
        self.lease_until = 0.
        self.active = None
        self.tasks = {}
        self.requests = {}
        self.online = True if mode != 'real-readonly' else None
        self.blocked = False
        self.fault = None
        self.map_key = ('demo', '1') if mode != 'real-readonly' else None
        self.maps = {('demo','1'): sample_map()} if mode != 'real-readonly' else {}
        self.store=store if mode!='real-readonly' else None
        if self.store:self.maps.update(self.store.load_all())
        self.mapping = False
        self.pose = [1.,1.,0.] if mode != 'real-readonly' else None
        self.telemetry = None
        self.backend = backend
        self.revision = 0

    def bump(self):
        self.revision += 1

    def _mock_only(self):
        need(self.mode != 'real-readonly', 'REAL_LOCKED', 'Physical task API disabled pending site validation', 423)

    def _session(self, session):
        need(session == self.session, 'STALE_SESSION', 'Refresh status; restart invalidates requests', 409)

    def _lease(self, who, lease):
        self.tick()
        need(self.owner == who and lease and self.lease == lease, 'NO_LEASE', 'Acquire a valid lease', 403)

    def acquire(self, who, session, ttl=10):
        with self.lock:
            self._mock_only(); self._session(session); self.tick()
            need(number(ttl) and 2 <= ttl <= 30, 'INVALID_REQUEST', 'ttl_s must be 2..30', 422)
            need(self.online and not self.blocked, 'NOT_READY', 'Disconnected or interlocked', 423)
            need(self.owner is None, 'BUSY', 'Lease already held')
            self.owner, self.lease = who, uuid.uuid4().hex
            self.lease_until = self.clock()+ttl; self.bump()
            return {'lease_id': self.lease, 'ttl_s': ttl, 'session_id': self.session}

    def heartbeat(self, who, session, lease, ttl=10):
        with self.lock:
            self._mock_only(); self._session(session); self._lease(who, lease)
            need(number(ttl) and 2 <= ttl <= 30, 'INVALID_REQUEST', 'ttl_s must be 2..30', 422)
            self.lease_until = self.clock()+ttl
            return {'lease_id': lease, 'ttl_s': ttl, 'session_id': self.session}

    def _finish(self, task, state, reason=None):
        task.update(state=state, reason=reason, updated_at=utc())
        if state == 'succeeded':
            task['progress'] = 1.0
        self.active = None
        self.bump()

    def _revoke(self, reason):
        if self.active is not None:
            t=self.tasks[self.active]
            if t.get('_ros') and t['state']=='running':
                try:rc,_=self.backend.cancel()
                except Exception:rc=4
                if rc not in (0,3):reason='CANCEL_UNCERTAIN'; self.blocked=True; self.fault=reason
            self._finish(t, 'failed', reason)
        self.owner = self.lease = None
        self.lease_until = 0.
        self.mapping = False
        self.bump()

    def release(self, who, session, lease):
        with self.lock:
            self._mock_only(); self._session(session); self._lease(who, lease)
            self._revoke('LEASE_RELEASED')
            return {'released': True, 'physical_stop_confirmed': False}

    def stop(self, session):
        with self.lock:
            self._mock_only(); self._session(session)
            self._revoke('STOP_REQUESTED'); self.blocked = True; self.fault = self.fault or 'STOP_REQUESTED'; self.bump()
            return {'software_lock': True, 'physical_stop_confirmed': False}

    def simulate(self, session, event):
        with self.lock:
            self._mock_only(); self._session(session)
            need(self.mode == 'mock', 'INVALID_MODE', 'Fault injection is mock-only', 423)
            need(event in {'disconnect','obstacle','reconnect','clear'}, 'INVALID_REQUEST', 'Unknown mock event', 422)
            if event in {'disconnect','obstacle'}:
                self.online = event != 'disconnect' and self.online
                self.blocked = True; self.fault = event.upper(); self._revoke(self.fault)
            elif event == 'reconnect':
                self.online = True  # Reconnection never rearms.
            else:
                need(self.online and self.owner is None and self.active is None, 'NOT_READY', 'Reconnect and stop first')
                self.blocked = False; self.fault = None
            self.bump(); return self.status()

    def _target(self, p):
        need(isinstance(p, dict) and set(p)=={'x','y','yaw'}, 'INVALID_REQUEST', 'Pose requires x,y,yaw', 422)
        need(all(number(p[k]) for k in p), 'INVALID_REQUEST', 'Finite numeric pose required', 422)
        need(abs(p['yaw']) <= math.pi, 'INVALID_REQUEST', 'yaw radians in [-pi,pi]', 422)
        grid = self.maps[self.map_key]
        x,y = p['x'],p['y']; w,h=grid['width'],grid['height']; r=grid['resolution_m']
        need(0 <= x < w*r and 0 <= y < h*r, 'INVALID_TARGET', 'Outside demo map', 422)
        need(grid['data'][int(y/r)*w+int(x/r)]==0, 'INVALID_TARGET', 'Occupied cell', 422)
        return [float(p[k]) for k in ('x','y','yaw')]

    def submit(self, who, req):
        with self.lock:
            self._mock_only(); self._session(req.get('session_id')); self.tick()
            tid=req.get('task_id'); kind=req.get('task_type'); lease=req.get('lease_id')
            need(identifier(tid), 'INVALID_REQUEST','Invalid task_id',422)
            # Replay of identical request by owner returns record, never executes again.
            if tid in self.tasks:
                need(self.requests[tid]==(who, req), 'ID_CONFLICT','task_id already used')
                return self.get_task(tid)
            self._lease(who,lease)
            need(self.online and not self.blocked, 'NOT_READY','Disconnected or interlocked',423)
            need(self.active is None and not self.mapping, 'BUSY','Another task or mapping active')
            need(len(self.tasks)<1000, 'CAPACITY','Restart local demo session after exporting records',503)
            need(kind in {'navigate','patrol','action'}, 'INVALID_REQUEST','Unknown task_type',422)
            timeout=req.get('timeout_s',30)
            need(number(timeout) and 1<=timeout<=300, 'INVALID_REQUEST','timeout_s must be 1..300',422)
            payload=req.get('payload'); need(isinstance(payload,dict),'INVALID_REQUEST','payload object required',422)
            points=[]
            if kind in {'navigate','patrol'}:
                expected={'map_id','map_version','frame_id', 'pose' if kind=='navigate' else 'poses'}
                need(set(payload)==expected,'INVALID_REQUEST','Unexpected/missing navigation fields',422)
                need((payload['map_id'],payload['map_version'])==self.map_key and payload['frame_id']=='map', 'MAP_MISMATCH','Load matching map version first')
                raw=[payload['pose']] if kind=='navigate' else payload['poses']
                need(isinstance(raw,list) and 1<=len(raw)<=100,'INVALID_REQUEST','1..100 poses required',422)
                points=[self._target(p) for p in raw]
            else:
                need(set(payload)=={'action_id'} and isinstance(payload['action_id'],str) and payload['action_id'] in ACTIONS,'INVALID_ACTION','Mock action not allowed',422)
            use_ros=self.mode=='offline' and kind in {'navigate','patrol'}
            if use_ros:
                need(self.backend is not None,'BACKEND_UNAVAILABLE','ROS offline backend not configured',503)
                try:self.backend.start(points)
                except Exception as e:raise Fault('BACKEND_UNAVAILABLE',str(e),503)
            self.requests[tid]=(who,copy.deepcopy(req))
            self.tasks[tid]={'task_id':tid,'task_type':kind,'owner':who,'state':'running','progress':0.,'reason':None,
                'created_at':utc(),'updated_at':utc(),'session_id':self.session,'simulated':True,
                'physical_stop_confirmed':False,'_start':self.clock(),'_deadline':self.clock()+timeout,
                '_elapsed':0.,'_duration':max(1.,len(points)*1.5),'_points':points,'_ros':use_ros,'_done':0}
            self.active=tid; self.bump()
            return self.get_task(tid)

    def tick(self):
        with self.lock:
            now=self.clock()
            if self.owner and now>=self.lease_until:
                self._revoke('LEASE_EXPIRED'); self.blocked=True; self.fault=self.fault or 'LEASE_EXPIRED'; self.bump()
            if self.active is None: return
            t=self.tasks[self.active]
            if now>=t['_deadline']:
                self._revoke('TASK_TIMEOUT'); self.blocked=True; self.fault=self.fault or 'TASK_TIMEOUT'; self.bump();return
            if t['state']!='running':return
            if t['_ros']:
                try:rc,count=self.backend.poll()
                except Exception:
                    self._revoke('BACKEND_FAILURE');self.blocked=True;self.fault=self.fault or 'BACKEND_FAILURE';return
                total=len(t['_points']); done=min(total,t['_done']+count)
                t['progress']=done/total; t['updated_at']=utc()
                if done:self.pose=t['_points'][done-1][:]
                if rc is not None:
                    if rc==0 and done==total:self._finish(t,'succeeded')
                    else:
                        reason='CANCEL_UNCERTAIN' if rc not in (0,2,3) else 'NAV_FAILED'
                        self._finish(t,'failed',reason);self._revoke(reason);self.blocked=True;self.fault=reason
                self.bump();return
            elapsed=t['_elapsed']+now-t['_start']; progress=min(1.,elapsed/t['_duration'])
            if progress!=t['progress']:
                t['progress']=progress; t['updated_at']=utc(); self.bump()
            if progress>=1:
                if t['_points']: self.pose=t['_points'][-1][:]
                self._finish(t,'succeeded')

    def get_task(self, tid):
        with self.lock:
            self.tick(); need(tid in self.tasks,'NOT_FOUND','Unknown task',404)
            return copy.deepcopy({k:v for k,v in self.tasks[tid].items() if not k.startswith('_')})

    def command(self, who, session, lease, tid, cmd):
        with self.lock:
            self._mock_only(); self._session(session); self._lease(who,lease)
            need(tid in self.tasks,'NOT_FOUND','Unknown task',404)
            t=self.tasks[tid]; need(t['owner']==who,'FORBIDDEN','Not task owner',403)
            if cmd=='cancel' and t['state']=='cancelled':return self.get_task(tid)
            need(tid==self.active,'INVALID_STATE','Task not active')
            if t['_ros'] and cmd in {'pause','cancel'} and t['state']=='running':
                try:rc,count=self.backend.cancel()
                except Exception:rc,count=4,0
                t['_done']=min(len(t['_points']),t['_done']+count)
                if rc==0 and t['_done']==len(t['_points']):self._finish(t,'succeeded');return self.get_task(tid)
                if rc!=3 or t['_done']>=len(t['_points']):
                    self._finish(t,'failed','CANCEL_UNCERTAIN');self._revoke('CANCEL_UNCERTAIN');self.blocked=True;self.fault='CANCEL_UNCERTAIN';return self.get_task(tid)
                t['progress']=t['_done']/len(t['_points'])
            if cmd=='pause':
                need(t['state']=='running','INVALID_STATE','Not running')
                t['_elapsed']+=self.clock()-t['_start']; t['state']='paused'
            elif cmd=='resume':
                need(t['state']=='paused' and self.online and not self.blocked,'INVALID_STATE','Cannot resume')
                if t['_ros']:
                    try:self.backend.start(t['_points'][t['_done']:])
                    except Exception as e:raise Fault('BACKEND_UNAVAILABLE',str(e),503)
                t['_start']=self.clock(); t['state']='running'
            elif cmd=='cancel': self._finish(t,'cancelled','CANCEL_REQUESTED')
            else:raise Fault('INVALID_REQUEST','Unknown command',422)
            t['updated_at']=utc(); self.bump(); return self.get_task(tid)

    def map_command(self, who, session, lease, cmd, mid=None, ver=None):
        with self.lock:
            self._mock_only(); self._session(session); self._lease(who,lease)
            need(self.online and not self.blocked,'NOT_READY','Interlocked',423)
            need(self.active is None,'BUSY','Task active')
            if cmd=='start':
                need(not self.mapping,'BUSY','Already mapping');self.mapping=True
            elif cmd=='stop':
                need(self.mapping,'INVALID_STATE','Not mapping');self.mapping=False
            elif cmd in {'save','load'}:
                need(not self.mapping,'BUSY','Stop mapping first')
                need(identifier(mid) and identifier(ver),'INVALID_REQUEST','Invalid map identity',422)
                key=(mid,ver)
                if cmd=='save':
                    need(key not in self.maps,'ID_CONFLICT','Map version immutable');need(len(self.maps)<100,'CAPACITY','Too many demo maps',503)
                    m=sample_map(mid,ver)
                    if self.store:self.store.save(m)
                    self.maps[key]=m
                else:
                    need(key in self.maps,'NOT_FOUND','Map not found',404); self.map_key=key;self.pose=None
            else:raise Fault('INVALID_REQUEST','Unknown map command',422)
            self.bump();return {'mapping':self.mapping,'map_id':self.map_key[0], 'map_version':self.map_key[1], 'simulated':True}

    def list_maps(self):
        with self.lock:return [{k:v for k,v in m.items() if k!='data'} for m in self.maps.values()]

    def get_map(self, mid, ver):
        with self.lock:
            need((mid,ver) in self.maps,'NOT_FOUND','Map not found',404)
            return copy.deepcopy(self.maps[mid,ver])

    def status(self):
        with self.lock:
            self.tick(); key=self.map_key or (None,None)
            return {'api_version':VERSION,'session_id':self.session,'timestamp':utc(),'revision':self.revision,
                    'mode':self.mode,'simulated':self.mode!='real-readonly','online':self.online,
                    'navigation_backend':{'mock':'synthetic_clock','offline':'private_mock_action','real-readonly':'disabled'}[self.mode],
                    'battery_percent':None,'pose':copy.deepcopy(self.pose),'pose_frame_id':'map' if self.pose is not None else None,
                    'map_id':key[0],'map_version':key[1],'mapping':self.mapping,'active_task_id':self.active,
                    'lease_owner':self.owner,'software_lock':self.blocked or self.owner is None or self.mode=='real-readonly',
                    'physical_motion_authorized':False,'physical_stop_confirmed':False,'fault':self.fault,
                    'sensors':{'scan':'unknown','odom':'unknown','camera':'unknown','imu':'unknown'},'telemetry':None}
