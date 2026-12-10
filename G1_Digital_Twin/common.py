"""Shared, read-only display snapshots. No robot control code."""
import json, math, os, time, xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

ROUTE = [[1.5,1.5],[4.8,1.5],[4.8,6.2],[8.5,6.2],[8.5,1.5]]

def atomic(path, value, json_mode=True):
    path=Path(path); tmp=path.with_name(path.name+'.tmp')
    tmp.write_text(json.dumps(value,allow_nan=False,separators=(',',':')) if json_mode else value)
    os.replace(tmp,path)

# Cache one immutable snapshot per reader; file inode changes on atomic replace.
_read_cache={}
def read(path):
    p=Path(path)
    with p.open() as f:
        st=os.fstat(f.fileno()); key=(st.st_ino,st.st_mtime_ns,st.st_size)
        entry=_read_cache.get(str(p))
        if entry and entry[0]==key:return entry[1]
        value=json.load(f)
    if len(_read_cache)>8:_read_cache.clear()
    _read_cache[str(p)]=(key,value)
    return value

def quat_mul(a,b): # xyzw
    x,y,z,w=a; X,Y,Z,W=b
    return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]

def rot(q,v):
    return quat_mul(quat_mul(q,[*v,0]),[-q[0],-q[1],-q[2],q[3]])[:3]

def axis_q(axis,a):
    n=math.sqrt(sum(x*x for x in axis)); return [*(x/n*math.sin(a/2) for x in axis),math.cos(a/2)]

def rpy_q(r,p,y):
    return quat_mul(quat_mul(axis_q([0,0,1],y),axis_q([0,1,0],p)),axis_q([1,0,0],r))

def compose(a,b):
    p,q=a; P,Q=b
    return ([x+y for x,y in zip(p,rot(q,P))],quat_mul(q,Q))

def numbers(s): return [float(x) for x in s.split()]
def origin(e):
    o=e.find('origin'); return ([0,0,0],[0,0,0,1]) if o is None else (numbers(o.get('xyz','0 0 0')),rpy_q(*numbers(o.get('rpy','0 0 0'))))

class Model:
    def __init__(self,path):
        self.path=Path(path); self.tree=ET.parse(path); self.links={e.get('name'):e for e in self.tree.findall('link')}; self.joints=self.tree.findall('joint')
        self.root,=set(self.links)-{j.find('child').get('link') for j in self.joints}
        self.moving={j.get('name'):j for j in self.joints if j.get('type') in ('revolute','continuous','prismatic') and j.find('mimic') is None}
        if self.root!='pelvis' or not self.moving: raise ValueError('Expected G1 pelvis-root URDF with movable joints')
    def neutral(self): return {n:self.clamp(n,0.) for n in self.moving}
    def clamp(self,n,v):
        j=self.moving[n]; lim=j.find('limit')
        return max(float(lim.get('lower','-inf')),min(float(lim.get('upper','inf')),v)) if lim is not None and j.get('type')!='continuous' else v
    def fk(self,pos,quat,angles):
        poses={self.root:(pos,quat)}; pending=list(self.joints)
        while pending:
            old=len(pending)
            for j in pending[:]:
                parent=j.find('parent').get('link'); child=j.find('child').get('link')
                if parent not in poses: continue
                t=compose(poses[parent],origin(j)); typ=j.get('type'); n=j.get('name'); a=angles.get(n,0.)
                mimic=j.find('mimic')
                if mimic is not None: a=angles[mimic.get('joint')]*float(mimic.get('multiplier','1'))+float(mimic.get('offset','0'))
                axis=j.find('axis'); v=numbers(axis.get('xyz')) if axis is not None else [1,0,0]
                if typ in ('revolute','continuous'): t=compose(t,([0,0,0],axis_q(v,a)))
                elif typ=='prismatic': t=compose(t,([a*x for x in v],[0,0,0,1]))
                elif typ!='fixed': raise ValueError('Unsupported joint '+typ)
                poses[child]=t; pending.remove(j)
            if len(pending)==old: raise ValueError('Invalid joint tree')
        return poses

def demo_map():
    return dict(width=100,height=80,resolution=.1,origin=[0,0,0,0,0,0,1],data=[100 if x<2 or x>=98 or y<2 or y>=78 or (25<=x<36 and 30<=y<53) or (61<=x<73 and 30<=y<48) else 0 for y in range(80) for x in range(100)])

@lru_cache(maxsize=1)
def _demo_grid():return demo_map()

def map_boxes(grid,limit=600):
    """Merge identical occupied row runs; only occupied cells, unknown stays unknown. Return center, half-size, quaternion."""
    if not grid: return []
    w,h,r=grid['width'],grid['height'],grid['resolution']; data=grid['data']; o=grid['origin']; active={}; rect=[]
    if not (w>0 and h>0 and r>0 and len(data)==w*h and w*h<=4000000): raise ValueError('Invalid/oversized map')
    for y in range(h):
        runs=set(); x=0
        while x<w:
            if data[y*w+x]<65: x+=1; continue
            a=x
            while x<w and data[y*w+x]>=65: x+=1
            runs.add((a,x))
        for run,y0 in list(active.items()):
            if run not in runs: rect.append((*run,y0,y)); del active[run]
        for run in runs: active.setdefault(run,y)
    rect.extend((*run,y0,h) for run,y0 in active.items())
    if len(rect)>limit: raise ValueError(f'Map has {len(rect)} occupied rectangles; 3D viewer limit {limit}. RViz retains full grid.')
    return [(compose((o[:3],o[3:]),([(a+b)*r/2,(c+d)*r/2,.45],[0,0,0,1]))[0],[(b-a)*r/2,(d-c)*r/2,.45],o[3:]) for a,b,c,d in rect]

def route_sample(route,dist):
    lens=[math.dist(a,b) for a,b in zip(route,route[1:])]; total=sum(lens); d=max(0,min(total,dist)); done=0
    if d>=total-1e-9:
        a,b=route[-2:]; return [*b,.78],rpy_q(0,0,math.atan2(b[1]-a[1],b[0]-a[0])),len(lens),total
    for i,(a,b,L) in enumerate(zip(route,route[1:],lens)):
        if d<L or i==len(lens)-1:
            u=min(1,d/L); return [a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]),.78],rpy_q(0,0,math.atan2(b[1]-a[1],b[0]-a[0])),done+int(u>=1),total
        d-=L; done+=1

def demo_state(model,elapsed,trail):
    p,q,done,total=route_sample(ROUTE,max(0,elapsed-8)*.42); a=model.neutral(); phase=math.sin(elapsed*5); moving=elapsed>8 and done<4
    for side,sign in [('left',1),('right',-1)]:
        for part,v in [('hip_pitch',.18*phase*sign),('knee',.12+.10*phase*sign),('ankle_pitch',-.06*phase*sign),('shoulder_pitch',-.16*phase*sign)]:
            n=f'{side}_{part}_joint'
            if n in a and moving: a[n]=model.clamp(n,v)
    # initial wave: synthetic joint animation, not a physical gait
    if elapsed<8:
        for n,v in [('right_shoulder_roll_joint',-.8),('right_elbow_joint',.9+.3*math.sin(elapsed*4))]:
            if n in a: a[n]=model.clamp(n,v)
    if not trail or math.dist(p[:2],trail[-1][:2])>.06: trail.append(p[:2])
    return dict(mode='DEMO',valid=True,wall_time=time.time(),position=p,quaternion=q,joints=a,map=_demo_grid(),map_id='demo-v1',plan=ROUTE,trail=trail[-1000:],waypoints=ROUTE[1:],completed=done,total=4,status='DONE' if done==4 else 'RUNNING' if elapsed>=8 else 'WAVE',progress=min(100,round(max(0,elapsed-8)*.42/total*100)))

def fresh(s,age=1.5):
    try: return s['valid'] and 0<=(time.monotonic()-s['monotonic_time'] if 'monotonic_time' in s else time.time()-s['wall_time'])<=age and len(s['position'])==3 and len(s['quaternion'])==4 and all(math.isfinite(x) for x in s['position']+s['quaternion']+list(s['joints'].values())) and abs(sum(x*x for x in s['quaternion'])-1)<.01
    except (KeyError,TypeError,ValueError): return False

def sample_points(path,maximum):
    if len(path)<=maximum: return path
    return [path[round(i*(len(path)-1)/(maximum-1))] for i in range(maximum)]


def path_dots(path,maximum):
    if len(path)<2: return path
    ls=[math.dist(a,b) for a,b in zip(path,path[1:])]; total=sum(ls)
    if total<=1e-9: return [path[0]]
    out=[]; i=0; base=0.; count=min(maximum,max(2,math.ceil(total/.15)+1))
    for k in range(count):
        d=total*k/(count-1)
        while i<len(ls)-1 and (ls[i]<=1e-9 or base+ls[i]<d): base+=ls[i]; i+=1
        u=max(0,min(1,(d-base)/ls[i])) if ls[i]>1e-9 else 0
        out.append([a+u*(b-a) for a,b in zip(path[i],path[i+1])])
    return out
