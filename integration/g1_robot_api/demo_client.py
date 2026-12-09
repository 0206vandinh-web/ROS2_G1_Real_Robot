"""C mock workflow smoke client, talks only to loopback. No secret printing."""
import argparse,json,time
from pathlib import Path
import httpx


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=8765);p.add_argument('--mode',choices=['mock','offline'],default='mock');a=p.parse_args()
    token=json.loads(Path('logs/g1_api_tokens.json').read_text())['dispatcher']
    with httpx.Client(base_url=f'http://127.0.0.1:{a.port}',headers={'Authorization':'Bearer '+token},timeout=15,trust_env=False) as c:
        def get(path):r=c.get(path);r.raise_for_status();return r.json()
        def post(path,obj):r=c.post(path,json=obj);r.raise_for_status();return r.json()
        s=get('/v1/status');assert s['mode']==a.mode and not s['physical_motion_authorized'] and s['map_id']=='demo' and s['map_version']=='1'
        session={'session_id':s['session_id']};lease=post('/v1/lease/acquire',{**session,'ttl_s':25});base={**session,'lease_id':lease['lease_id']}
        import uuid
        try:
            for kind,payload in [('navigate',{'map_id':'demo','map_version':'1','frame_id':'map','pose':{'x':2.,'y':2.,'yaw':0.}}),('action',{'action_id':'wave'})]:
                tid=uuid.uuid4().hex;q={**base,'task_id':tid,'task_type':kind,'payload':payload,'timeout_s':25.}
                t=post('/v1/tasks',q);assert t['simulated']
                deadline=time.monotonic()+25
                while t['state'] in ('running','paused') and time.monotonic()<deadline:
                    time.sleep(.25);t=get('/v1/tasks/'+tid)
                assert t['state']=='succeeded',t
                assert not t['physical_stop_confirmed'];print('[PASS]',kind,'SIMULATED',flush=True)
                post('/v1/lease/heartbeat',{**base,'ttl_s':25})
            # For ROS offline: additionally require a terminal cancellation result on fake server.
            if a.mode=='offline':
                tid=uuid.uuid4().hex;payload={'map_id':'demo','map_version':'1','frame_id':'map','poses':[{'x':2.,'y':2.,'yaw':0.} for _ in range(4)]}
                post('/v1/tasks',{**base,'task_id':tid,'task_type':'patrol','payload':payload,'timeout_s':25.})
                # Wait for at least one completed goal; remaining goals make cancellation test deterministic.
                end=time.monotonic()+12
                while time.monotonic()<end:
                    t=get('/v1/tasks/'+tid)
                    if t['progress']>0:break
                    if t['state']!='running':raise RuntimeError(t)
                    time.sleep(.1)
                assert t['progress']>0 and t['state']=='running',t
                t=post('/v1/tasks/'+tid+'/command',{**base,'command':'cancel'});assert t['state']=='cancelled',t
                print('[PASS] ROS private mock Action terminal cancellation',flush=True)
        finally:
            try:post('/v1/lease/release',base)
            except httpx.HTTPStatusError:pass
        assert get('/v1/status')['software_lock']
        print('[PASS] workflow API smoke, locked after release; NO physical motion')
if __name__=='__main__':main()
