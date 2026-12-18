"""Range exposure and fixed-correspondence information analysis; no estimator replay."""
from pathlib import Path
from collections import defaultdict
import csv,json,sys
import numpy as np
import rosbag
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,'/tools')
from metrics import matrix,spectrum,rotation
r=Path('/run-experiment');out=Path('/out');caps=[20.,30.,40.,50.,60.,80.]
T=np.array([.04165,.02326,-.0284])
def rows(p):
 with p.open() as f:return list(csv.DictReader(f))
obs=rows(r/'diagnostics/observations.csv');first={}
for o in obs:first.setdefault(o['scan_id'],o)
frames=rows(r/'diagnostics/frames.csv')
# Full output exposure, recover LiDAR-frame deskewed points from published IMU-body cloud.
counts=[];stamps=[];totals=[]
for path in sorted((r/'raw').glob('cloud*.bag')):
 with rosbag.Bag(str(path)) as bag:
  for _,m,_ in bag.read_messages(topics=['/cloud_registered_body']):
   assert m.header.frame_id=='body'
   fields={f.name:f for f in m.fields};dt=np.dtype({'names':['x','y','z'],'formats':['<f4']*3,'offsets':[fields[v].offset for v in ['x','y','z']],'itemsize':m.point_step})
   a=np.frombuffer(m.data,dt);p=np.column_stack([a[v] for v in ['x','y','z']]).astype(float)-T
   distance=np.linalg.norm(p,axis=1);assert np.isfinite(distance).all()
   counts.append([int((distance<=cap).sum()) for cap in caps]);totals.append(len(p));stamps.append(m.header.stamp.to_nsec())
assert len(counts)==4034 and len(set(stamps))==len(stamps)
counts=np.array(counts);totals=np.array(totals);fractions=counts/totals[:,None]
exposure=[]
for j,cap in enumerate(caps):
 exposure.append({'max_range_m':cap,'retained_points':int(counts[:,j].sum()),'total_points':int(totals.sum()),'retained_point_fraction':float(counts[:,j].sum()/totals.sum()),'per_scan_retained_fraction_median':float(np.median(fractions[:,j])),'per_scan_retained_fraction_p05':float(np.percentile(fractions[:,j],5)),'minimum_dense_retained_points':int(counts[:,j].min())})
with (out/'whole-sequence-range-counts.csv').open('w',newline='') as f:
 w=csv.writer(f);w.writerow(['end_ns','original_dense_points']+['le_%dm'%c for c in caps]);w.writerows([stamp,n,*v] for stamp,n,v in zip(stamps,totals,counts))

accepted=defaultdict(list);supports=defaultdict(list)
with (r/'diagnostics/correspondences.csv').open() as f:
 for v in csv.DictReader(f):
  if v['call']=='1' and v['reason']=='6':
   supports[(v['scan_id'],v['index'])].append(v)
   if v['neighbor_index']=='0':accepted[v['scan_id']].append(v)
detail=[];maxerr=0.
for sid,block in accepted.items():
 o=first[sid];p=np.array([[float(v[k]) for k in ['bx','by','bz']] for v in block]);n=np.array([[float(v[k]) for k in ['nx','ny','nz']] for v in block]);res=np.array([float(v['residual']) for v in block]);d=np.linalg.norm(p,axis=1);R=rotation([o[k] for k in ['qx','qy','qz','qw']]);H=np.column_stack([n,np.cross(p+T,n@R)]);noise=float(o['R']);G=H.T@H/noise
 maxerr=max(maxerr,float(np.linalg.norm(G-matrix(o))/np.linalg.norm(G)))
 full=spectrum(G,len(p));u=full['u']
 # Recreate S for evaluation along the SAME original weak direction.
 def schur(h):
  # Residualize translation columns against rotational columns using SVD,
  # avoiding explicit inversion and preserving translation metric.
  A=h[:,3:];B=h[:,:3];U,s,_=np.linalg.svd(A,full_matrices=False);rank=int((s>1e-4*max(s[0],1e-30)).sum());B=B-U[:,:rank]@(U[:,:rank].T@B);return B.T@B/noise
 Sall=schur(H);baseweak=float(u@Sall@u)
 for cap in [*caps,None]:
  mask=np.ones(len(p),bool) if cap is None else d<=cap;h=H[mask];N=len(h)
  if N:
   S=schur(h);ev=np.maximum(np.linalg.eigvalsh(S),0);dx=np.linalg.lstsq(h,-res[mask],rcond=1e-8)[0];ratio=float(u@S@u/baseweak) if baseweak>1e-8 else None
  else:ev=np.zeros(3);dx=np.full(6,np.nan);ratio=0. if baseweak>1e-8 else None
  detail.append({'scan_id':sid,'relative_s':float(o['relative_s']),'max_range_m':cap,'original_accepted':len(p),'retained_accepted':N,'retained_point_fraction':N/len(p),'original_weak_direction_information_fraction':ratio,'S_min_absolute':float(ev[0]),'S_max_absolute':float(ev[-1]),'S_min_over_max':float(ev[0]/ev[-1]) if ev[-1]>1e-8 else None,'pose_only_linear_dx_m':None if not N else float(dx[0]),'pose_only_linear_translation_m':None if not N else float(np.linalg.norm(dx[:3]))})
case=[v for v in detail if v['scan_id']=='1543']
window=[]
for cap in [*caps,None]:
 group=[v for v in detail if v['max_range_m']==cap];valid=[v['original_weak_direction_information_fraction'] for v in group if v['original_weak_direction_information_fraction'] is not None]
 window.append({'max_range_m':cap,'scans':len(group),'retained_accepted_fraction_median':float(np.median([v['retained_point_fraction'] for v in group])),'retained_weak_information_fraction_median':float(np.median(valid)),'retained_weak_information_fraction_p05':float(np.percentile(valid,5)),'minimum_accepted':min(v['retained_accepted'] for v in group)})

# Deterministic leave-one-neighbor-out normal stability, using the original QR model.
stability=[]
for (sid,idx),block in supports.items():
 if sid!='1543':continue
 v=block[0];q=np.array([[float(a[k]) for k in ['qx','qy','qz']] for a in block]);n=np.array([float(v[k]) for k in ['nx','ny','nz']]);angles=[]
 for j in range(len(q)):
  qq=np.delete(q,j,axis=0);nv=np.linalg.lstsq(qq,-np.ones(len(qq)),rcond=None)[0];norm=np.linalg.norm(nv)
  if norm>0:angles.append(float(np.degrees(np.arccos(np.clip(abs((nv/norm)@n),0,1)))))
 stability.append({'point_index':idx,'range_m':float(np.linalg.norm([float(v[k]) for k in ['bx','by','bz']])),'max_leave_one_out_normal_angle_deg':max(angles),'median_leave_one_out_normal_angle_deg':float(np.median(angles))})
normal={}
for label,group in [('le40m',[v for v in stability if v['range_m']<=40]),('gt40m',[v for v in stability if v['range_m']>40])]:
 normal[label]={'count':len(group),'max_leave_one_out_angle_deg_median':float(np.median([v['max_leave_one_out_normal_angle_deg'] for v in group])),'max_leave_one_out_angle_deg_max':max(v['max_leave_one_out_normal_angle_deg'] for v in group)}
assert np.all(np.diff(counts,axis=1)>=0) and np.all(counts<=totals[:,None])
assert maxerr<1e-8
for sid in accepted:
 rr=[v for v in detail if v['scan_id']==sid];assert all(v['retained_accepted']<=v['original_accepted'] for v in rr)
 assert all(v['original_weak_direction_information_fraction'] is None or -1e-7<=v['original_weak_direction_information_fraction']<=1+1e-7 for v in rr)
report={'scope':'Exploratory maximum-range exposure and fixed-correspondence information checks; no new odometry/map/ICP optimization','caps_m':caps,'range_definition':'Euclidean LiDAR-origin distance in already deskewed scan; whole sequence recovered from IMU-body XYZ using fixed extrinsic translation. Not raw firing-time range.','whole_sequence_exposure':exposure,'window_fixed_correspondences':window,'scan1543_fixed_correspondences':case,'independent_Gram_recompute_max_relative_error':maxerr,'numerical_validation':'Monotone counts, correspondence Gram reconstruction, and information-retention bounds passed; SVD cutoff 1e-4 corresponds to eigenvalue cutoff 1e-8 in rotation Gram.','scan1543_leave_one_out_normal_stability':normal,'far_leave_one_out_details':[v for v in stability if v['range_m']>40],'limits':['Filtered dense counts are before a NEW voxelization and do not predict actual remaining matched counts.','Fixed accepted correspondences and old map; no map evolution or new nearest neighbors.','SVD residualization cutoff is numerical and not a physical degeneracy threshold.','Leave-one-out QR on four points is a sensitivity probe, not calibrated normal variance or correspondence truth.','Chosen caps are exploratory probes, not selected indoor defaults.']}
(out/'range-review.json').write_text(json.dumps(report,indent=2)+'\n')
with (out/'window-fixed-correspondences.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(detail[0]));w.writeheader();w.writerows(detail)
fig,ax=plt.subplots(1,2,figsize=(13,5),constrained_layout=True)
ax[0].plot(caps,[v['retained_point_fraction'] for v in exposure],'o-',label='whole sequence dense points');ax[0].set_ylabel('retained fraction');ax[0].set_xlabel('maximum LiDAR-origin range (m)');ax[0].legend();ax[0].grid(alpha=.3)
finite=[v for v in window if v['max_range_m'] is not None]
ax[1].plot(caps,[v['retained_accepted_fraction_median'] for v in finite],'o-',label='window accepted points, median');ax[1].plot(caps,[v['retained_weak_information_fraction_median'] for v in finite],'o-',label='original weak direction information, median');ax[1].set_xlabel('maximum range (m), fixed correspondences');ax[1].legend();ax[1].grid(alpha=.3)
fig.suptitle('Range limits: information loss can exceed point loss. No estimator replay or accuracy claim.')
fig.savefig(out/'range-information.png',dpi=150);plt.close(fig)
print(json.dumps(report,indent=2))
