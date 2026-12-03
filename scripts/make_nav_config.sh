#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
/usr/bin/python3 - <<'PY'
import yaml
from pathlib import Path
p=Path('config/nav2_real_candidate.yaml')
if p.exists():raise SystemExit('Candidate already exists; not overwriting')
d=yaml.safe_load(Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml').read_text())
def visit(x):
 if isinstance(x,dict):
  if 'use_sim_time' in x:x['use_sim_time']=False
  for v in x.values():visit(v)
visit(d)
a=d['amcl']['ros__parameters'];a.update(base_frame_id='base_link',odom_frame_id='odom',global_frame_id='map',scan_topic='/scan',set_initial_pose=False)
for k in ('local_costmap','global_costmap'):
 q=d[k][k]['ros__parameters'];q.update(robot_base_frame='base_link',robot_radius=.45)
 for layer in ('obstacle_layer','voxel_layer'):
  if layer in q and 'scan' in q[layer]:q[layer]['scan']['topic']='/scan'
f=d['controller_server']['ros__parameters']['FollowPath'];f.update(max_vel_x=.15,min_vel_x=0.,max_speed_xy=.15,max_vel_theta=.25,min_speed_xy=0.,min_speed_theta=0.,acc_lim_x=.25,decel_lim_x=-.25,acc_lim_theta=.4,decel_lim_theta=-.4)
if 'velocity_smoother' in d:d['velocity_smoother']['ros__parameters'].update(max_velocity=[.15,0.,.25],min_velocity=[-.10,0.,-.25],max_accel=[.25,0.,.4],max_decel=[-.25,0.,-.4])
p.write_text(yaml.safe_dump(d,sort_keys=False));print('Candidate only: verify footprint, sensor frames, stopping distance and controller behavior before enabling motion:',p)
PY
