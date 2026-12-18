from pathlib import Path
import csv,json,shutil,sys
from collections import defaultdict
import numpy as np
import rosbag,rospy,cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,'/tools')
from metrics import matrix,spectrum
r=Path('/run-experiment');out=Path('/out')
report=json.loads((out/'review.json').read_text())
if not (out/'review-first-pass.json').exists():shutil.copy2(out/'review.json',out/'review-first-pass.json')
def rows(p):
 with p.open() as f:return list(csv.DictReader(f))
obs=rows(r/'diagnostics/observations.csv');frames=rows(r/'diagnostics/frames.csv');by=defaultdict(list)
for o in obs:by[o['scan_id']].append(o)
values=[];zero=[];smallnegative=0
for f in frames:
 valid=[o for o in by[f['scan_id']] if int(o['valid'])]
 if not valid:continue
 o=valid[0];G=matrix(o);sp=spectrum(G,int(o['accepted']));tol=1e-8*max(float(np.linalg.eigvalsh(G[:3,:3])[-1]),1.)
 eig=np.maximum(sp['S'],0);raw=sp['S'];smallnegative+=int(raw[0]<0)
 if eig[-1]<=tol:zero.append(f['scan_id']);continue
 values.append(float(eig[0]/eig[-1]))
report['whole_sequence']['Sratio']=dict(zip(['min','p25','median','p75','p95','max'],map(float,np.percentile(values,[0,25,50,75,95,100]))))
report['whole_sequence']['S0_per_point']['min']=max(report['whole_sequence']['S0_per_point']['min'],0.)
report['whole_sequence']['Tratio']['min']=max(report['whole_sequence']['Tratio']['min'],0.)
report['descriptive_threshold_sensitivity_not_GT_labels']={str(t):sum(v<t for v in values) for t in [.001,.01,.05]}
report['numerical_spectrum_review']={'numerically_zero_S_spectrum_scans':len(zero),'scan_ids':zero,'defined_ratio_count':len(values),'small_negative_min_eigenvalue_scan_count':smallnegative,'policy':'At numerical tolerance 1e-8 * max(lambda_max(Gtt),1), roundoff-negative eigenvalues are clipped only for derived ratios, and zero-over-zero spectra receive no ratio. Original matrices/metrics untouched. Not a physical degeneracy threshold.'}
case=next(v for v in report['cases'] if v['scan_id']=='1543')
report['iteration_exit_evidence']={'scan_id':'1543','last_position_step_xyz_m':case['calls'][-1]['next_state_position_change_xyz_m'],'last_position_step_norm_m':case['calls'][-1]['next_state_position_change_m'],'position_component_convergence_limit_m':.001,'conclusion':'Last returned position step violates the existing component-wise convergence bound; with four calls at maximum_iter=3 this is an iteration-budget exit, not a settled final step. Direct internal exit-reason/dx log was not recorded.'}

# Detailed accepted geometry, using the actual first/last call on the focus scan.
detail=defaultdict(list);allrows=defaultdict(list)
with (r/'diagnostics/correspondences.csv').open() as f:
 for v in csv.DictReader(f):
  if v['scan_id']=='1543':
   allrows[v['call']].append(v)
   if v['reason']=='6' and v['neighbor_index']=='0':detail[v['call']].append(v)
fig,axes=plt.subplots(2,2,figsize=(14,9),constrained_layout=True)
report['range_contributions_1543']={}
for col,call in enumerate(['1','4']):
 block=detail[call];p=np.array([[float(v[k]) for k in ['wx','wy','wz']] for v in block]);n=np.array([[float(v[k]) for k in ['nx','ny','nz']] for v in block]);b=np.array([[float(v[k]) for k in ['bx','by','bz']] for v in block]);ranges=np.linalg.norm(b,axis=1)
 stats={}
 for name,mask in [('le10m',ranges<=10),('10to40m',(ranges>10)&(ranges<=40)),('gt40m',ranges>40)]:
  stats[name]={'accepted':int(mask.sum()),'normal_x_information_fraction':float(np.sum(n[mask,0]**2)/np.sum(n[:,0]**2))}
 report['range_contributions_1543'][call]=stats
 o=by['1543'][int(call)-1];u=spectrum(matrix(o),int(o['accepted']))['u'];origin=np.array([float(o[k]) for k in ['px','py','pz']])
 for row,(a1,a2) in enumerate([(0,1),(0,2)]):
  ax=axes[row,col];ax.scatter(p[:,a1],p[:,a2],s=5,c='navy',label='accepted scan points')
  supports=[v for v in allrows[call] if v['reason']=='6'];q=np.array([[float(v[k]) for k in ['qx','qy','qz']] for v in supports]);ax.scatter(q[:,a1],q[:,a2],s=2,c='orange',alpha=.3,label='actual map supports')
  for i in range(0,len(p),max(1,len(p)//30)):ax.arrow(p[i,a1],p[i,a2],n[i,a1],n[i,a2],width=.005,color='gray')
  ax.scatter(origin[a1],origin[a2],c='r',marker='x');ax.arrow(origin[a1],origin[a2],3*u[a1],3*u[a2],color='r',width=.03)
  ax.set_aspect('equal');ax.set_title('Call '+call+'; '+'XYZ'[a1]+'/'+'XYZ'[a2]);ax.grid(alpha=.3)
axes[0,0].legend();fig.suptitle('Actual accepted scan/map supports; normal arrows; weak direction red. No physical correspondence ground truth.')
fig.savefig(out/'accepted-geometry.png',dpi=150);plt.close(fig)

# Minimal independent scene context at three preselected phases.
targets=[]
for t in [152.8,154.2,155.3]:targets.append(min(frames,key=lambda f:abs(float(f['relative_s'])-t)))
camera=[]
with rosbag.Bag('/datasets/Corridor01.bag') as bag:
 start=bag.get_start_time();fig,ax=plt.subplots(2,3,figsize=(16,8),constrained_layout=True)
 for col,f in enumerate(targets):
  stamp=int(f['end_ns'])/1e9
  for row,topic in enumerate(['/camera/color/image_raw/compressed','/cv_camera/image_raw/compressed']):
   choices=list(bag.read_messages(topics=[topic],start_time=rospy.Time.from_sec(stamp-.2),end_time=rospy.Time.from_sec(stamp+.2)))
   _,m,_=min(choices,key=lambda x:abs(x[1].header.stamp.to_sec()-stamp));img=cv2.imdecode(np.frombuffer(m.data,np.uint8),cv2.IMREAD_COLOR)
   ax[row,col].imshow(cv2.cvtColor(img,cv2.COLOR_BGR2RGB));ax[row,col].axis('off');ax[row,col].set_title('Scan %s; bag +%.3fs'%(f['scan_id'],m.header.stamp.to_sec()-start))
   camera.append({'scan_id':f['scan_id'],'topic':topic,'image_stamp':m.header.stamp.to_sec(),'delta_s':m.header.stamp.to_sec()-stamp})
 fig.suptitle('Independent image context: before, at and after update; images are not metric pose truth')
 fig.savefig(out/'scene-context.png',dpi=150);plt.close(fig)
report['scene_camera_metadata']=camera
(out/'review.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:report[k] for k in ['numerical_spectrum_review','iteration_exit_evidence','range_contributions_1543']},indent=2))
