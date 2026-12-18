from pathlib import Path
import csv,json,hashlib,shutil,subprocess
from collections import defaultdict
import numpy as np
import rosbag
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import sys
sys.path.insert(0,'/tools')
from metrics import matrix,spectrum,rotation
r=Path('/run-experiment');out=Path('/out');base=Path('/baseline')
def rows(p):
 with p.open() as f:return list(csv.DictReader(f))
def summary(v):
 a=np.asarray(v,dtype=float);a=a[np.isfinite(a)]
 return dict(zip(['min','p25','median','p75','p95','max'],map(float,np.percentile(a,[0,25,50,75,95,100])))) if len(a) else None
frames=rows(r/'diagnostics/frames.csv');obs=rows(r/'diagnostics/observations.csv');metrics=rows(r/'derived/diagnosis/frame-metrics.csv')
by=defaultdict(list)
for o in obs:by[o['scan_id']].append(o)
report={'scope':'Read-only review of completed manual experiment; no SLAM/ICP replay','input_files':{},'exit':{'SIGINT_to_SIGTERM_s':15.117,'return_value':-15,'stage':'after native PCD save confirmation; exact blocking stack not captured'}}
for p in list((r/'diagnostics').glob('*.csv'))+[r/'PCD/scans.pcd',r/'derived/trajectory.tum']:
 h=hashlib.sha256()
 with p.open('rb') as f:
  for chunk in iter(lambda:f.read(8*1024*1024),b''):h.update(chunk)
 report['input_files'][str(p.relative_to(r))]={'bytes':p.stat().st_size,'sha256':h.hexdigest()}
report['active_files']=list(map(str,(r/'raw').glob('*.active')))

def pcd(p):
 with p.open('rb') as f:
  header={}
  while True:
   line=f.readline().decode().strip()
   if line and not line.startswith('#'):v=line.split();header[v[0]]=v[1:]
   if line.startswith('DATA '):break
  offset=f.tell()
 names=header['FIELDS'];sizes=list(map(int,header['SIZE']));counts=list(map(int,header['COUNT']));assert set(counts)=={1} and set(sizes)=={4} and set(header['TYPE'])=={'F'}
 n=int(header['POINTS'][0]);dt=np.dtype([(x,'<f4') for x in names]);assert offset+n*dt.itemsize==p.stat().st_size
 return np.memmap(str(p),dtype=dt,mode='r',offset=offset,shape=(n,)),header
a,head=pcd(r/'PCD/scans.pcd');b,_=pcd(base/'PCD/scans.pcd');assert len(a)==len(b)
same=True;maxdiff=0.;finite=True
for k in range(0,len(a),500000):
 for field in ['x','y','z','intensity']:
  aa=a[field][k:k+500000];bb=b[field][k:k+500000];same &= np.array_equal(aa,bb);maxdiff=max(maxdiff,float(np.max(np.abs(aa-bb))));finite &= bool(np.isfinite(aa).all())
report['native_pcd']={'points':len(a),'header_payload_size_valid':True,'XYZI_finite':finite,'all_XYZI_exactly_equal_baseline':same,'max_XYZI_difference':maxdiff}

# Verify entire recorded cloud sequence, not just the preview sample.
def clouds(folder):
 for p in sorted(folder.glob('cloud*.bag')):
  with rosbag.Bag(str(p)) as bag:
   for _,m,_ in bag.read_messages(topics=['/cloud_registered']):
    fields={f.name:f for f in m.fields};dt=np.dtype({'names':['x','y','z','intensity'],'formats':['<f4']*4,'offsets':[fields[v].offset for v in ['x','y','z','intensity']],'itemsize':m.point_step})
    v=np.frombuffer(m.data,dt);yield m.header.stamp.to_nsec(),np.column_stack([v[k] for k in ['x','y','z','intensity']])
from itertools import zip_longest
count=0;points=0
for aa,bb in zip_longest(clouds(r/'raw'),clouds(base/'raw')):
 assert aa is not None and bb is not None
 assert aa[0]==bb[0] and np.array_equal(aa[1],bb[1]),('cloud mismatch',count)
 count+=1;points+=len(aa[1])
report['all_recorded_world_clouds']={'count':count,'points':points,'all_timestamps_and_XYZI_exactly_equal_baseline':True}

derived=[]
for m in metrics:
 if not int(m['valid_calls']):continue
 v={k:float(m[k]) for k in ['relative_s','update_m','weak_update_m','S0_per_point','S1_per_point','S2_per_point','T0_per_point','T2_per_point','weak_P_pred','weak_P_post']};v['scan_id']=m['scan_id']
 G=matrix(next(o for o in by[m['scan_id']] if int(o['valid'])));tol=1e-8*max(float(np.linalg.eigvalsh(G[:3,:3])[-1]),1.)
 sp=spectrum(G,int(next(o for o in by[m['scan_id']] if int(o['valid']))['accepted']))
 eig=np.maximum(sp['S'],0)
 v['Sratio']=float(eig[0]/eig[-1]) if eig[-1]>tol else float('nan');v['Tratio']=max(v['T0_per_point'],0)/max(v['T2_per_point'],1e-30)
 v['S0_per_point']=max(v['S0_per_point'],0)
 derived.append(v)
report['whole_sequence']={k:summary([m[k] for m in derived]) for k in ['Sratio','Tratio','S0_per_point','update_m']}
report['descriptive_threshold_sensitivity_not_GT_labels']={str(t):sum(m['Sratio']<t for m in derived) for t in [.001,.01,.05]}
report['numerically_zero_S_spectrum_scans']=sum(not np.isfinite(m['Sratio']) for m in derived)
report['per_scan_accepted_first_call']=summary([int(by[f['scan_id']][0]['accepted']) for f in frames if by[f['scan_id']]])
report['local_windows']={}
for label,lo,hi in [('preceding',152,154.1),('jump_neighborhood',154.1,154.4),('following',154.4,157)]:
 group=[v for v in derived if lo<=v['relative_s']<hi]
 report['local_windows'][label]={'range_s':[lo,hi],'scans':len(group),**{k:summary([m[k] for m in group]) for k in ['Sratio','S0_per_point','update_m']}}

# Recompute the pose Jacobian from detailed accepted points and normals.
selected={v['scan_id'] for v in derived if 152<=v['relative_s']<=157}
details=defaultdict(list)
with (r/'diagnostics/correspondences.csv').open() as f:
 for v in csv.DictReader(f):
  if v['scan_id'] in selected and v['neighbor_index']=='0':details[(v['scan_id'],v['call'])].append(v)
caseids=['1539','1540','1541','1542','1543','1544','1545'];report['cases']=[];callsout=[]
extrinsic=np.array([.04165,.02326,-.0284]);max_gram_error=0.
for sid in caseids:
 f=next(v for v in frames if v['scan_id']==sid);os=by[sid];case={'scan_id':sid,'relative_s':float(f['relative_s']),'begin_ns':int(f['begin_ns']),'end_ns':int(f['end_ns']),'preprocessed':int(f['preprocessed']),'downsampled':int(f['downsampled']),'net_update_m':float(np.linalg.norm([float(f['post_p'+k])-float(f['pred_p'+k]) for k in 'xyz'])),'calls':[]}
 states=[np.array([float(o[k]) for k in ['px','py','pz']]) for o in os]+[np.array([float(f['post_p'+k]) for k in 'xyz'])]
 for j,o in enumerate(os):
  N=int(o['accepted']);sp=spectrum(matrix(o),N);dt=states[j+1]-states[j]
  source=details[(sid,o['call'])];accepted=[v for v in source if v['reason']=='6']
  p=np.array([[float(v[k]) for k in ['bx','by','bz']] for v in accepted]);n=np.array([[float(v[k]) for k in ['nx','ny','nz']] for v in accepted]);res=np.array([float(v['residual']) for v in accepted]);R=rotation([o[k] for k in ['qx','qy','qz','qw']]);A=np.cross(p+extrinsic,n@R);H=np.column_stack([n,A]);G=H.T@H/float(o['R'])
  err=np.linalg.norm(G-matrix(o))/max(np.linalg.norm(G),1);max_gram_error=max(max_gram_error,err)
  # This is a local linear least-squares solution, NOT the filter's applied update.
  gn=np.linalg.lstsq(H,-res,rcond=1e-8)[0]
  v={'scan_id':sid,'call':int(o['call']),'relative_s':float(o['relative_s']),'rematch':int(o['rematch']),'accepted':N,'downsampled':int(o['downsampled']),'S_eigenvalues_per_point':sp['normalized_S'].tolist(),'Sratio':float(sp['S'][0]/sp['S'][-1]),'weak_direction_world':sp['u'].tolist(),'next_state_position_change_m':float(np.linalg.norm(dt)),'next_state_position_change_xyz_m':dt.tolist(),'next_change_projection_on_current_weak_m':float(abs(sp['u']@dt)),'fit_abs_p50':float(o['fit_abs_p50']),'accepted_abs_p50':float(o['accepted_abs_p50']),'accepted_abs_p95':float(o['accepted_abs_p95']),'normal_abs_x_p50':float(np.median(np.abs(n[:,0]))),'normal_fraction_abs_x_lt_0p1':float(np.mean(np.abs(n[:,0])<.1)),'local_linear_LS_translation_m':gn[:3].tolist(),'source_gram_recompute_relative_error':float(err)}
  case['calls'].append(v);callsout.append({k:val for k,val in v.items() if not isinstance(val,list)})
 report['cases'].append(case)
report['independent_jacobian_recompute_max_relative_error']=max_gram_error
sens=rows(r/'derived/diagnosis/schur-sensitivity.csv');ss=defaultdict(list)
for v in sens:ss[v['scan_id']].append(float(v['min_S_per_point']))
report['schur_rtol_sensitivity']={'largest_per_scan_range':max(max(v)-min(v) for v in ss.values()),'rtol_values':[1e-6,1e-8,1e-10]}
with (out/'focus-calls.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(callsout[0]));w.writeheader();w.writerows(callsout)
for n in ['full-timeline.png','focus-timeline.png','local-correspondences.png','map-before-after.png']:shutil.copy2(r/'derived/diagnosis'/n,out/n)
# Add per-call sequence plots; point direction evidence remains in source CSV.
focus=[v for v in derived if 152<=v['relative_s']<=157];fig,ax=plt.subplots(3,1,figsize=(12,9),sharex=True,constrained_layout=True)
t=[v['relative_s'] for v in focus]
ax[0].semilogy(t,[v['Sratio'] for v in focus],'.-');ax[0].set_ylabel('S min / max (first valid call)')
ax[1].plot(t,[v['update_m'] for v in focus],'.-',label='net update');ax[1].plot(t,[v['weak_update_m'] for v in focus],'.-',label='weak direction projection');ax[1].legend();ax[1].set_ylabel('m')
for a in ax:a.grid(alpha=.3);a.axvline(float(next(v for v in derived if v['scan_id']=='1543')['relative_s']),c='r',ls=':')
for case in report['cases']:
 for c in case['calls']:ax[2].scatter(c['relative_s']+.015*(c['call']-2.5),c['next_state_position_change_m'],s=20,label=None)
ax[2].set_ylabel('next iterate position change (m)');ax[2].set_xlabel('seconds from first processed scan (not bag origin)')
fig.savefig(out/'focus-interpretation.png',dpi=150);plt.close(fig)
(out/'review.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k not in ['input_files','cases']},indent=2))
print('FOCUS CASES',json.dumps(report['cases'],indent=2))
