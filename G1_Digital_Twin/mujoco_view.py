import argparse,time,sys
import numpy as np
import mujoco as mj
from common import read,fresh,map_boxes,path_dots,Model
p=argparse.ArgumentParser(); p.add_argument('--scene',required=True); p.add_argument('--state'); p.add_argument('--check-model',metavar='URDF'); p.add_argument('--root',default='pelvis'); a=p.parse_args()
m=mj.MjModel.from_xml_path(a.scene); d=mj.MjData(m)
free=[i for i in range(m.njnt) if int(m.jnt_type[i])==int(mj.mjtJoint.mjJNT_FREE)]
if len(free)!=1: sys.exit('Require exactly one free root joint')
r=free[0]; root=mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,int(m.jnt_bodyid[r]));
if root!=a.root: sys.exit(f'Root {root} differs from reviewed root {a.root}')
adr=int(m.jnt_qposadr[r]); mapping={mj.mj_id2name(m,mj.mjtObj.mjOBJ_JOINT,i):int(m.jnt_qposadr[i]) for i in range(m.njnt) if int(m.jnt_type[i]) in (int(mj.mjtJoint.mjJNT_HINGE),int(mj.mjtJoint.mjJNT_SLIDE))}
def validate_names(expected):
    missing=set(expected)-set(mapping); extra=set(mapping)-set(expected)
    print(f"MuJoCo joints: total={m.njnt}, movable={len(mapping)}, expected={len(expected)}, nq={m.nq}",flush=True)
    if missing or extra:
        print("Joint inventory:", [(mj.mj_id2name(m,mj.mjtObj.mjOBJ_JOINT,i),int(m.jnt_type[i])) for i in range(m.njnt)],flush=True)
        raise SystemExit(f"Joint names mismatch BEFORE GUI: missing={sorted(missing)}, extra={sorted(extra)}")
if a.check_model:
    validate_names(Model(a.check_model).moving)
    print("[PASS] Model joint name coverage (not real hardware mapping)",flush=True)
    sys.exit(0)
if not a.state: p.error('--state required unless --check-model is used')
try: initial=read(a.state)
except (OSError,ValueError) as e: sys.exit(f'Cannot read initial state: {e}')
if not fresh(initial): sys.exit('No fresh initial state; not opening GUI')
validate_names(initial['joints'])
d.qpos[adr:adr+7]=[*initial['position'],initial['quaternion'][3],*initial['quaternion'][:3]]
for n,x in initial['joints'].items(): d.qpos[mapping[n]]=x
mj.mj_forward(m,d)
import mujoco.viewer
last=None; boxes=[]; mid=None
with mj.viewer.launch_passive(m,d) as v:
    with v.lock():
        v.cam.lookat[:]=[initial['position'][0],initial['position'][1],.6]
        v.cam.distance=5.0
    while v.is_running():
        try: s=read(a.state)
        except (OSError,ValueError): s={}
        ok=fresh(s) and set(s['joints'])==set(mapping); msg='STALE / INVALID STATE OR JOINT SET — frozen, not live'
        with v.lock():
            sc=v.user_scn; sc.ngeom=0
            def geom(kind,xyz,size,q,color):
                if sc.ngeom>=sc.maxgeom: return
                mat=np.zeros(9); mj.mju_quat2Mat(mat,np.array([q[3],*q[:3]],dtype=float)); mj.mjv_initGeom(sc.geoms[sc.ngeom],kind,np.array(size,dtype=float),np.array(xyz,dtype=float),mat,np.array(color,dtype=np.float32)); sc.ngeom+=1
            if ok:
                d.qpos[adr:adr+7]=[*s['position'],s['quaternion'][3],*s['quaternion'][:3]]
                for n,x in s['joints'].items(): d.qpos[mapping[n]]=x
                d.qvel[:]=0; mj.mj_forward(m,d) # never step physics in mirror mode
                if s.get('map_id')!=mid:
                    try: boxes=map_boxes(s.get('map'),limit=300)
                    except ValueError as e: print(e,flush=True); boxes=[]
                    mid=s.get('map_id')
                for xyz,size,q in boxes: geom(mj.mjtGeom.mjGEOM_BOX,xyz,size,q,[.5,.55,.6,.8])
                for key,c in [('plan',[.1,.35,1,1]),('trail',[.1,.9,.2,1])]:
                    for x,y in path_dots(s.get(key,[]),100): geom(mj.mjtGeom.mjGEOM_SPHERE,[x,y,.07],[.06,.06,.06],[0,0,0,1],c)
                for i,(x,y) in enumerate(s.get('waypoints',[])[:40]):
                    n=s.get('completed'); c=[.1,.9,.2,1] if n is not None and i<n else [1,.65,.1,1] if n==i else [.1,.35,1,1]; geom(mj.mjtGeom.mjGEOM_SPHERE,[x,y,.2],[.14]*3,[0,0,0,1],c)
                msg=f"{s['mode']} | {s['status']} | {s.get('completed')}/{s.get('total')} | {s.get('progress')}%"
            else: geom(mj.mjtGeom.mjGEOM_BOX,[*d.qpos[adr:adr+2],float(d.qpos[adr+2])+1.2],[.15]*3,[0,0,0,1],[1,.1,.1,1])
        if msg!=last: print('MuJoCo:',msg,flush=True); last=msg
        v.sync(); time.sleep(.08)
