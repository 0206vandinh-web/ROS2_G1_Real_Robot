import argparse,json,math
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('file');a=p.parse_args();valid=0;invalid=0;maxgap=0.;prev=None;first=None;last=None;end_state=None;maps=0
with Path(a.file).open() as f:
 for line in f:
  d=json.loads(line);t=d['recorded_at'];first=t if first is None else first;last=t
  if prev is not None:maxgap=max(maxgap,t-prev)
  prev=t
  if d['valid']:valid+=1;end_state={k:d.get(k) for k in ('mode','status','completed','total','progress')};maps+=int('map' in d)
  else:invalid+=1
print(json.dumps(dict(valid_samples=valid,invalid_transitions=invalid,duration_s=None if first is None else round(last-first,2),max_record_gap_s=round(maxgap,3),map_changes=maps,last_valid=end_state,note='5Hz recording sample, not a rendering or physical sync latency measurement. Long gap can indicate recorder stall or repeated stale status.'),ensure_ascii=False,indent=2))
