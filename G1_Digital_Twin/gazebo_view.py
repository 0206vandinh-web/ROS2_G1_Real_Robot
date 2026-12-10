"""Gazebo Classic visual model built from the actual URDF visual meshes and FK."""
import argparse, math, os, signal, subprocess, time, xml.etree.ElementTree as E
from pathlib import Path
from urllib.parse import unquote,urlparse
from common import Model,origin,read,fresh,map_boxes,atomic,path_dots

def elem(p,k,v=None,**attrs):
    e=E.SubElement(p,k,attrs)
    if v is not None: e.text=str(v)
    return e

def rpy(q):
    x,y,z,w=q; return [math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1,min(1,2*(w*y-z*x)))),math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]
def fmt(v): return ' '.join(map(str,v))
def obj(world,name,pos,q,geometry,color=None,vispose=None):
    m=elem(world,'model',name=name); elem(m,'static','true'); elem(m,'pose',fmt([*pos,*rpy(q)])); l=elem(m,'link',name='visual_link'); v=elem(l,'visual',name='visual');
    if vispose: elem(v,'pose',fmt([*vispose[0],*rpy(vispose[1])]))
    v.append(geometry)
    if color: mat=elem(v,'material'); elem(mat,'ambient',fmt(color)); elem(mat,'diffuse',fmt(color))
    return m

def geom(kind,value):
    g=E.Element('geometry'); e=elem(g,kind)
    if kind=='mesh': elem(e,'uri',value[0]); elem(e,'scale',value[1])
    elif kind=='sphere': elem(e,'radius',value)
    elif kind=='box': elem(e,'size',fmt(value))
    return g

def make_world(model,s,work,plugin):
    root=E.Element('sdf',version='1.6'); w=elem(root,'world',name='twin'); elem(w,'gravity','0 0 0'); scene=elem(w,'scene'); elem(scene,'ambient','0.7 0.7 0.7 1'); light=elem(w,'light',name='sun',type='directional'); elem(light,'direction','-0.5 0.4 -1'); elem(light,'diffuse','0.8 0.8 0.8 1'); gui=elem(w,'gui'); cam=elem(gui,'camera',name='user_camera'); elem(cam,'pose','12 -10 11 0 0.65 2.25'); plug=elem(w,'plugin',name='g1_twin',filename=str(plugin)); elem(plug,'pose_file',str(work/'poses.txt'))
    # Every URDF visual uses its own static Gazebo model; transforms come from the shared FK.
    visuals=[]
    for link,l in model.links.items():
        for v in l.findall('visual'):
            g=v.find('geometry'); mesh=g.find('mesh');
            if mesh is not None:
                uri=mesh.get('filename'); path=Path(unquote(urlparse(uri).path)) if uri.startswith('file://') else model.path.parent/uri
                if not path.is_file(): raise ValueError('Unresolved mesh: '+uri)
                shape=geom('mesh',(path.resolve().as_uri(),mesh.get('scale','1 1 1')))
            elif g.find('box') is not None: shape=geom('box',[float(x) for x in g.find('box').get('size').split()])
            elif g.find('sphere') is not None: shape=geom('sphere',g.find('sphere').get('radius'))
            elif g.find('cylinder') is not None:
                shape=E.Element('geometry'); cyl=elem(shape,'cylinder'); elem(cyl,'radius',g.find('cylinder').get('radius')); elem(cyl,'length',g.find('cylinder').get('length'))
            else: raise ValueError('Unsupported URDF visual')
            c=v.find('material/color'); color=[float(x) for x in c.get('rgba').split()] if c is not None else [.8,.82,.85,1]; name=f'twin_link_{len(visuals)}'; obj(w,name,[0,0,-20],[0,0,0,1],shape,color,origin(v)); visuals.append((name,link))
    if not visuals: raise ValueError('No G1 visuals')
    for i,(xyz,size,q) in enumerate(map_boxes(s.get('map'))): obj(w,f'wall_{i}',xyz,q,geom('box',[v*2 for v in size]),[.5,.55,.6,1])
    grid=s.get('map'); o=grid['origin'] if grid else [0,0,0,0,0,0,1]
    from common import compose
    if grid:
        wh=[grid['width']*grid['resolution'],grid['height']*grid['resolution']]; xyz,q=compose((o[:3],o[3:]),([wh[0]/2,wh[1]/2,-.04],[0,0,0,1])); obj(w,'floor',xyz,q,geom('box',wh+[.08]),[.8,.8,.8,1])
    for key,num,color,r in [('plan',100,[.1,.35,1,1],.07),('trail',100,[.1,.9,.2,1],.07),('done',40,[.1,.9,.2,1],.15),('current',1,[1,.65,.1,1],.15),('pending',40,[.1,.35,1,1],.15),('stale',1,[1,.1,.1,1],.2)]:
        for i in range(num): obj(w,f'twin_{key}_{i}',[0,0,-20],[0,0,0,1],geom('sphere',r),color)
    E.ElementTree(root).write(work/'twin.world',encoding='unicode'); return visuals

def main():
    p=argparse.ArgumentParser(); p.add_argument('--model',required=True); p.add_argument('--state',required=True); p.add_argument('--work',required=True); p.add_argument('--plugin',required=True); a=p.parse_args(); work=Path(a.work).resolve(); work.mkdir(exist_ok=True); model=Model(a.model)
    s=read(a.state)
    if not fresh(s) or not s.get('map'): raise SystemExit('Wait for valid state and a map before launching Gazebo')
    mid=s.get('map_id'); visuals=make_world(model,s,work,Path(a.plugin).resolve()); port=11491; env=dict(os.environ,GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',GAZEBO_IP='127.0.0.1'); procs=[]; last=None
    def line(name,pos,q=[0,0,0,1]): return name+' '+fmt([*pos,*q])+'\n'
    try:
        atomic(work/'poses.txt','',False); procs.append(subprocess.Popen(['gzserver',str(work/'twin.world')],env=env)); time.sleep(2); procs.append(subprocess.Popen(['gzclient'],env=env))
        while all(p.poll() is None for p in procs):
            try: s=read(a.state)
            except (OSError,ValueError): s={}
            ok=fresh(s) and s.get('map_id')==mid; out=[]; text='STALE or MAP CHANGED — reopen Gazebo after new map; no live pose'
            if ok:
                poses=model.fk(s['position'],s['quaternion'],s['joints']); out.extend(line(n,*poses[l]) for n,l in visuals); n=s.get('completed'); pts=s.get('waypoints',[]); groups={'plan':path_dots(s.get('plan',[]),100),'trail':path_dots(s.get('trail',[]),100),'done':pts[:n] if n is not None else [],'current':pts[n:n+1] if n is not None else [],'pending':pts[n+1:] if n is not None else pts,'stale':[]}; text=f"{s['mode']} | {s['status']} | {n}/{s.get('total')} | {s.get('progress')}%"
            else:
                # Remove stale robot instead of presenting frozen pose as live.
                out.extend(line(n,[0,0,-20]) for n,l in visuals); groups={'stale':[[0,0]]}
            for k,num in [('plan',100),('trail',100),('done',40),('current',1),('pending',40),('stale',1)]:
                pts=groups.get(k,[])
                for i in range(num): out.append(line(f'twin_{k}_{i}',[*pts[i],.18 if k not in ('plan','trail') else .08] if i<len(pts) else [0,0,-20]))
            atomic(work/'poses.txt',''.join(out),False)
            if text!=last: print('Gazebo:',text,flush=True); last=text
            time.sleep(.10)
    except KeyboardInterrupt: pass
    finally:
        for p in procs: p.terminate()
        for p in procs:
            try: p.wait(timeout=5)
            except subprocess.TimeoutExpired: p.kill(); p.wait()
if __name__=='__main__':
    def stop(signum,frame): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    main()
