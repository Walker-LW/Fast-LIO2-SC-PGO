"""Inspect recorded support neighborhoods, without new registration or labels."""
from pathlib import Path
import csv,json
from collections import defaultdict
import numpy as np
r=Path('/run-experiment');out=Path('/out');groups=defaultdict(list)
with (r/'diagnostics/correspondences.csv').open() as f:
 for v in csv.DictReader(f):
  if v['scan_id']=='1543' and v['call'] in ['1','4'] and v['reason']=='6':groups[(v['call'],v['index'])].append(v)
result=[]
for (call,index),rows in groups.items():
 v=rows[0];b=np.array([float(v[k]) for k in ['bx','by','bz']]);p=np.array([float(v[k]) for k in ['wx','wy','wz']]);n=np.array([float(v[k]) for k in ['nx','ny','nz']]);q=np.array([[float(a[k]) for k in ['qx','qy','qz']] for a in rows]);center=q.mean(axis=0);cov=(q-center).T@(q-center)/len(q);e,U=np.linalg.eigh(cov);e=np.maximum(e,0)
 result.append({'call':int(call),'source_index':int(index),'range_m':float(np.linalg.norm(b)),'residual_m':float(v['residual']),'nx':float(n[0]),'source_world_xyz':p.tolist(),'support_center_world_xyz':center.tolist(),'support_pca_std_m':np.sqrt(e).tolist(),'second_over_largest_spread':float(e[1]/max(e[2],1e-30)),'rms_distance_to_fitted_plane_m':float(np.sqrt(np.mean((q@n+float(v['d']))**2))),'pca_min_normal_abs_dot_fitted':float(abs(U[:,0]@n))})
summary={}
for call in [1,4]:
 for label,subset in [('le40m',[v for v in result if v['call']==call and v['range_m']<=40]),('gt40m',[v for v in result if v['call']==call and v['range_m']>40])]:
  summary[str(call)+'_'+label]={'count':len(subset),'range_m_median':float(np.median([v['range_m'] for v in subset])),'abs_residual_m_median':float(np.median([abs(v['residual_m']) for v in subset])),'support_second_std_m_median':float(np.median([v['support_pca_std_m'][1] for v in subset])),'second_over_largest_spread_median':float(np.median([v['second_over_largest_spread'] for v in subset])),'rms_plane_m_median':float(np.median([v['rms_distance_to_fitted_plane_m'] for v in subset]))}
obs={}
with (r/'diagnostics/observations.csv').open() as f:
 for o in csv.DictReader(f):
  if o['scan_id']=='1543':obs[o['call']]=o
ls={}
for call in ['1','4']:
 subset=[v[0] for (c,i),v in groups.items() if c==call]
 b=np.array([[float(v[k]) for k in ['bx','by','bz']] for v in subset]);n=np.array([[float(v[k]) for k in ['nx','ny','nz']] for v in subset]);res=np.array([float(v['residual']) for v in subset]);x,y,z,w=[float(obs[call][k]) for k in ['qx','qy','qz','qw']]
 R=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
 H=np.column_stack([n,np.cross(b+np.array([.04165,.02326,-.0284]),n@R)])
 rr=np.linalg.norm(b,axis=1);ls[call]={}
 for label,mask in [('all',np.ones(len(b),bool)),('le40m',rr<=40)]:
  dx=np.linalg.lstsq(H[mask],-res[mask],rcond=1e-8)[0]
  ls[call][label]={'points':int(mask.sum()),'translation_xyz_m':dx[:3].tolist(),'rotation_local_rad':dx[3:].tolist()}
 ls[call]['far_unique_five_point_neighborhoods']=len({tuple(sorted(tuple(float(v[k]) for k in ['qx','qy','qz']) for v in vv)) for (c,i),vv in groups.items() if c==call and np.linalg.norm([float(vv[0][k]) for k in ['bx','by','bz']])>40})
payload={'meaning':'Recorded nearest-neighbor support geometry, not independent correspondence correctness','summary':summary,'fixed_correspondence_pose_only_LS':ls,'LS_limit':'Sensitivity calculation only: no IMU prior, no full-state covariance, no rematching, not an applied ESIKF update or tested production range rule','far_points':[v for v in result if v['range_m']>40]}
(out/'support-inspection.json').write_text(json.dumps(payload,indent=2)+'\n');print(json.dumps({'summary':summary,'fixed_correspondence_pose_only_LS':ls},indent=2))
