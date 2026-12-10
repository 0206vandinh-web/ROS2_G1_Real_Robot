"""Local bounded JSONL recorder for display snapshots, not raw sensor bag."""
import argparse,json,signal,time,os,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'G1_Digital_Twin'))
from common import read,fresh

def main():
 p=argparse.ArgumentParser();p.add_argument('--state',required=True);p.add_argument('--output',required=True);a=p.parse_args();out=Path(a.output);out.parent.mkdir(parents=True,exist_ok=True);fd=os.open(out,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600);stop=False;last=None;lastmap=object()
 def halt(*_):
  nonlocal stop;stop=True
 signal.signal(signal.SIGTERM,halt);signal.signal(signal.SIGINT,halt)
 with os.fdopen(fd,'w') as f:
  while not stop:
   try:s=read(a.state);good=fresh(s)
   except (OSError,ValueError):s={};good=False
   key=(good,s.get('wall_time')) if good else (False,s.get('status','NO STATE'))
   if key!=last:
    row={'recorded_at':time.time(),'valid':good,'mode':s.get('mode','UNKNOWN'),'status':s.get('status','STALE') if good else 'STALE / INVALID'}
    if good:
     row.update({k:s.get(k) for k in ('wall_time','position','quaternion','joints','map_id','plan','waypoints','completed','total','progress')})
     if s.get('map_id')!=lastmap:row['map']=s.get('map');lastmap=s.get('map_id')
    line=json.dumps(row,allow_nan=False,separators=(',',':'))+'\n'
    if f.tell()+len(line.encode())>128*1024*1024: print('Recorder reached 128 MiB cap; display continues',flush=True);break
    f.write(line);f.flush();last=key
   time.sleep(.2)
 print('Snapshot recording:',out,flush=True)
if __name__=='__main__':main()
