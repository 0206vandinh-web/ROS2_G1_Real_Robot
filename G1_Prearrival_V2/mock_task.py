"""Test dispatcher for MOCK localhost only, no real motion backend."""
import json,time,uuid
from pathlib import Path
import httpx

def main():
 token=json.loads(Path('logs/g1_api_tokens.json').read_text())['dispatcher']
 with httpx.Client(base_url='http://127.0.0.1:8765',headers={'Authorization':'Bearer '+token},timeout=5,trust_env=False,follow_redirects=False) as c:
  def get(path):r=c.get(path);r.raise_for_status();return r.json()
  def post(path,d):r=c.post(path,json=d);r.raise_for_status();return r.json()
  s=get('/v1/status')
  if s['mode']!='mock' or s['physical_motion_authorized'] is not False or s['map_id']!='demo' or s['map_version']!='1':raise RuntimeError('Only fresh mock demo map accepted')
  lease=post('/v1/lease/acquire',{'session_id':s['session_id'],'ttl_s':25.});base={'session_id':s['session_id'],'lease_id':lease['lease_id']};tid=uuid.uuid4().hex
  try:
   t=post('/v1/tasks',{**base,'task_id':tid,'task_type':'patrol','timeout_s':20.,'payload':{'map_id':'demo','map_version':'1','frame_id':'map','poses':[{'x':2.,'y':2.,'yaw':0.},{'x':3.,'y':2.,'yaw':0.}]}})
   print('session_id='+s['session_id']+' task_id='+tid,flush=True);end=time.monotonic()+20
   while t['state'] in ('running','paused') and time.monotonic()<end:time.sleep(.25);t=get('/v1/tasks/'+tid)
   if t['state']!='succeeded' or t['simulated'] is not True:raise RuntimeError(t)
   print(json.dumps(t,indent=2));print('[PASS] MOCK ONLY; B can read this task until A server restarts')
  finally:post('/v1/lease/release',base)
if __name__=='__main__':main()
