import os, sys, math, xml.etree.ElementTree as ET
from pathlib import Path
import yaml
D=Path(__file__).resolve().parent
ROOT=D.parent.parent

def cfg():
    return yaml.safe_load((D/'settings.yaml').read_text())

def urdf(c):
    p=(ROOT/c['urdf']).resolve()
    tree=ET.parse(p); r=tree.getroot()
    links={x.attrib['name'] for x in r.findall('link')}
    children={x.find('child').attrib['link'] for x in r.findall('joint')}
    roots=links-children
    if len(roots)!=1: raise ValueError(f'Unexpected roots {roots}')
    movable={j.attrib['name'] for j in r.findall('joint') if j.attrib['type'] not in ('fixed',) and j.find('mimic') is None}
    if movable != set(c['joint_map']):
        raise ValueError(f'Joint mapping mismatch: missing={movable-set(c["joint_map"])} extra={set(c["joint_map"])-movable}')
    indices=list(c['joint_map'].values())
    if len(set(indices))!=len(indices) or any(type(i)!=int or not 0<=i<29 for i in indices): raise ValueError('invalid index mapping')
    for mesh in r.iter('mesh'):
        fn=mesh.attrib.get('filename','')
        if fn.startswith('package://'):
            name, rel=fn[10:].split('/',1)
            from ament_index_python.packages import get_package_share_directory
            try: path=Path(get_package_share_directory(name))/rel
            except Exception:
                parent=next((q for q in p.parents if q.name==name),None)
                if parent is None: raise
                path=parent/rel
        elif fn.startswith('file://'): path=Path(fn[7:])
        else: path=p.parent/fn
        if not path.is_file(): raise ValueError(f'Missing mesh: {path}')
        mesh.set('filename',path.resolve().as_uri())
    return r, next(iter(roots)), links

def inspect(c):
    p=(ROOT/c['urdf']).resolve(); print('URDF',p)
    r=ET.parse(p).getroot()
    links={x.attrib['name'] for x in r.findall('link')}
    print('ROOT:',links-{x.find('child').attrib['link'] for x in r.findall('joint')})
    for j in r.findall('joint'):
        if j.attrib['type']!='fixed' or any(s in j.attrib['name'].lower() for s in ('lidar','livox','mid360','imu')):
            print(ET.tostring(j,encoding='unicode').strip())
    try:
        _, root,_=urdf(c); print('Candidate mesh and joint names: PASS; physical model still requires confirmation:',root)
    except Exception as e: print('MODEL CHECK FAILED:',e)

def scan(c):
    params={'min_height':float(c['scan_min_height']),'max_height':float(c['scan_max_height']), 'angle_min':-math.pi,'angle_max':math.pi,'angle_increment':math.pi/180,'scan_time':0.1,'range_min':float(c['scan_range_min']),'range_max':float(c['scan_range_max']),'use_inf':'true'}
    if c['scan_target_frame']:
        if not c['extrinsics_verified']: raise ValueError('Target frame needs verified extrinsics')
        params['target_frame']=c['scan_target_frame']; params['transform_tolerance']=0.1
    if not params['min_height']<params['max_height'] or not 0<=params['range_min']<params['range_max']: raise ValueError('Bad scan limits')
    for k,v in params.items():
        for s in ('-p',f'{k}:={v}'):
            sys.stdout.buffer.write(s.encode()+b'\0')

def topic(name,rel=False,trans=False):
    return {'Value':name,'Reliability Policy':'Reliable' if rel else 'Best Effort','Durability Policy':'Transient Local' if trans else 'Volatile','History Policy':'Keep Last','Depth':5}

def rviz(c, mode):
    if mode not in ('odom','lidar','model','map'): raise ValueError('bad view mode')
    fixed={'odom':'odom','lidar':'livox_frame','model':'pelvis','map':'map'}[mode]
    if mode=='model':
        _, fixed,_=urdf(c)
    def item(cls,name,**kw): return {'Class':'rviz_default_plugins/'+cls,'Name':name,'Enabled':True,**kw}
    ds=[item('Grid','Ground',**{'Cell Size':1,'Plane Cell Count':40}),item('TF','TF',**{'Show Names':True,'Show Axes':True}),
        item('RobotModel','G1 real joints',**{'Enabled':mode!='lidar','Description Source':'Topic','Description Topic':topic('/g1_viz/robot_description',True,True)}),
        item('Odometry','Real pose',Enabled=mode in ('odom','map'),Topic=topic('/g1_viz/odom'),Keep=1,Shape={'Value':'Arrow','Color':'255; 50; 50'}),
        item('PointCloud2','MID360',Enabled=mode!='model',Topic=topic('/g1_viz/cloud'),Style='Points',**{'Size (Pixels)':3,'Color Transformer':'FlatColor','Color':'0; 255; 120','Decay Time':0}),
        item('LaserScan','Scan (preview unless calibrated)',Enabled=mode!='model',Topic=topic('/g1_viz/scan'),Style='Points',**{'Size (Pixels)':4,'Color Transformer':'FlatColor','Color':'255; 80; 80'}),
        item('Path','Real odometry path',Enabled=mode in ('odom','map'),Topic=topic('/g1_viz/path',True),Color='255; 220; 0'),
        item('Marker','Live pose / speed / IMU text',Enabled=mode in ('odom','map'),Topic=topic('/g1_viz/status',True)),
        item('Map','SLAM Toolbox map',Enabled=mode=='map',Topic=topic('/g1_viz/map',True,True)),
        item('PointCloud2','Vendor SLAM cloud',Enabled=False,Topic=topic('/unitree/slam_mapping/points'),Style='Points')]
    config={'Panels':[{'Class':'rviz_common/Displays','Name':'Displays'},{'Class':'rviz_common/Views','Name':'Views'}], 'Visualization Manager':{'Class':'','Enabled':True,'Displays':ds,'Global Options':{'Fixed Frame':fixed,'Background Color':'35; 35; 35','Frame Rate':30},'Tools':[{'Class':'rviz_default_plugins/'+x} for x in ('Interact','MoveCamera','Select','Measure')], 'Views':{'Current':{'Class':'rviz_default_plugins/Orbit','Distance':5.0,'Pitch':0.5,'Yaw':0.8,'Focal Point':{'X':0,'Y':0,'Z':0.8}}}}}
    (D/f'{mode}.rviz').write_text(yaml.safe_dump(config,sort_keys=False)); print('RViz fixed frame:',fixed)

def mapping(c):
    if not (c['mapping_verified'] and c['extrinsics_verified'] and c['model_confirmed'] and c['clock_mode']=='raw' and c['scan_target_frame'] and c['slam_base_frame']):
        raise ValueError('MAPPING LOCKED: verified model/extrinsics, native clock, horizontal scan, stable planar base-to-scan transform required')
    from ament_index_python.packages import get_package_share_directory
    p=Path(get_package_share_directory('slam_toolbox'))/'config/mapper_params_online_async.yaml'
    params=yaml.safe_load(p.read_text()); v=params['slam_toolbox']['ros__parameters']
    v.update({'odom_frame':'odom','map_frame':'map','base_frame':c['slam_base_frame'],'scan_topic':'/g1_viz/scan','mode':'mapping','use_sim_time':False,'max_laser_range':float(c['map_max_laser_range'])})
    (D/'mapping.yaml').write_text(yaml.safe_dump(params,sort_keys=False)); print('Prepared mapping parameters; running live checks next')

if __name__=='__main__':
    try:
        action=sys.argv[1]; c=cfg()
        if action=='inspect': inspect(c)
        elif action=='scan': scan(c)
        elif action=='rviz': rviz(c,sys.argv[2])
        elif action=='mapping': mapping(c)
    except Exception as e:
        print(f'ERROR: {e}',file=sys.stderr); sys.exit(1)
