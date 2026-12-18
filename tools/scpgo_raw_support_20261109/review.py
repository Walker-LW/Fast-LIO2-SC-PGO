"""Compare dense/coarse historical surface support for fixed existing transforms."""
from pathlib import Path
import sys,json,ctypes as ct
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,'/prior')
from prepare import read_pcd,sha,write_pcd
O=Path('/out');P=Path('/prior');R=Path('/run');OLD=Path('/previous')
lib=ct.CDLL('/prior/libnearest.so');ptr=ct.c_void_p
lib.make_tree.argtypes=[ptr,ct.c_int];lib.make_tree.restype=ptr
lib.query_tree.argtypes=[ptr,ptr,ct.c_int,ct.c_int,ptr,ptr];lib.query_tree.restype=ct.c_int
lib.free_tree.argtypes=[ptr]
class Tree:
 def __init__(self,a):
  a=np.ascontiguousarray(a,dtype='f4');self.handle=lib.make_tree(a.ctypes.data,len(a))
 def query(self,a,k=1):
  a=np.ascontiguousarray(a,dtype='f4');d=np.empty((len(a),k),'f4');idx=np.empty((len(a),k),'i4')
  assert lib.query_tree(self.handle,a.ctypes.data,len(a),k,d.ctypes.data,idx.ctypes.data)==0
  return np.sqrt(d.astype(float)),idx
 def __del__(self):lib.free_tree(self.handle)
def warp(a,T):return a@T[:3,:3].T+T[:3,3]
def rigid(T):
 a=T.copy();u,s,v=np.linalg.svd(T[:3,:3]);a[:3,:3]=u@np.diag([1,1,np.linalg.det(u@v)])@v;return a
def surface(a,target,tree,k,radius):
 d,ids=tree.query(a,k);q=target[ids];center=q.mean(axis=1);z=q-center[:,None,:]
 ev,V=np.linalg.eigh(z.transpose(0,2,1)@z/k);norm=V[:,:,0]
 planar=(ev[:,0]/np.maximum(ev[:,1],1e-15)<.1)&(ev[:,1]/np.maximum(ev[:,2],1e-15)>.05)
 valid=planar&(d[:,-1]<=radius)&(d[:,0]<=1)
 n=norm[valid];x=a[valid];res=abs(np.sum(n*(x-center[valid]),axis=1))
 output={'k':k,'max_support_radius_m':radius,'source_points':len(a),'nearest_within1_n':int(np.sum(d[:,0]<=1)),
 'compact_planar_n':int(valid.sum()),'spatial_cells_02m':len(np.unique(np.floor(center[valid]/.2).astype(int),axis=0)) if valid.any() else 0,
 'pointplane_abs_residual_median_m':float(np.median(res)) if len(res) else None,
 'planar_dominant_normal_axis_counts':np.bincount(np.argmax(abs(n),axis=1),minlength=3).tolist() if len(n) else [0,0,0]}
 if len(n)>=6:
  rot=np.cross(x,n);U,s,_=np.linalg.svd(rot,full_matrices=False);rank=np.sum(s>s[0]*1e-8)
  B=n-U[:,:rank]@(U[:,:rank].T@n);S=B.T@B;lam,E=np.linalg.eigh(S)
  output['conditional_schur_eigenvalues']=lam.tolist();output['conditional_eigen_ratio']=float(max(lam[0],0)/max(lam[-1],1e-15))
 return output

assert not (O/'report.json').exists(),'Refuse overwrite'
meta=json.loads((P/'manifest.json').read_text());analysis=json.loads((P/'analysis.json').read_text())
poses0=np.loadtxt(R/'backend/odom_poses.txt').reshape(-1,3,4);poses=np.tile(np.eye(4),(len(poses0),1,1));poses[:,:3,:]=poses0
poses=np.array([rigid(t) for t in poses]);inputs={}
def freeze(p):inputs[str(p)]=sha(p)
freeze(P/'analysis.json');freeze(P/'manifest.json');freeze(R/'backend/odom_poses.txt')
protocol={'date':'2026-11-09','question':'Do original dense historical scans supply compact planar support missing from 0.4m targets?',
 'scope':'Fixed12pairs, fixed existing single/window transforms, no ICP, no larger window, no factor graph.',
 'comparisons':'Identical source query points and candidate transform; coarse archived target versus original historical keyframe scans0.4m before voxelization.',
 'settings':{'k':[10,20,40],'radii_m':[.5,1.],'planarity_lambda0_over_lambda1':.1,'transverse_lambda1_over_lambda2':.05,'nearest_distance_m':1.,'support_cell_m':.2},
 'limits':['Diagnostic thresholds exploratory, no truth labels','Dense history inherits frontend distortion','Conditional normal/Schur support not calibrated covariance','Spatial cells approximate coverage, not independent surfaces','Metrics cannot certify a loop without independent validation'],
 'stopping':'One descriptive pass through12pairs; no registration or threshold selection from results'}
(O/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
records=[];plotdata={}
for p,c in meta['pairs']:
 tag=f'{p}-{c}';coarse_path=OLD/f'{tag}-target.pcd';freeze(coarse_path);coarse=read_pcd(coarse_path)[:,:3]
 dense=[];used=[];rootinv=np.linalg.inv(poses[p])
 for j in range(max(0,p-25),min(len(poses),p+26)):
  f=R/f'backend/Scans/{j:06d}.pcd';freeze(f);raw=read_pcd(f)[:,:3];dense.append(warp(raw,rootinv@poses[j]));used.append(j)
 dense=np.concatenate(dense);assert np.isfinite(dense).all();trees={'coarse':Tree(coarse),'dense':Tree(dense)}
 for mode in ['single','window']:
  f=P/f'inputs/{tag}-{mode}.pcd';freeze(f);src=read_pcd(f)[:,:3];mask=np.linalg.norm(src,axis=1)<=40;src=src[mask]
  row=next(x for x in analysis['results'] if x['pair']==tag and x['mode']==mode);T=np.array(row['matrix']).reshape(4,4);a=warp(src,T)
  item={'pair':tag,'mode':mode,'source_query_n':len(src),'historical_frames':used,'coarse_target_n':len(coarse),'dense_target_n':len(dense),'targets':{}}
  for label,target in [('coarse',coarse),('dense',dense)]:
   d,_=trees[label].query(a);item['targets'][label]={'nearest_mse_m2':float(np.mean(d[:,0]**2)),
    'support':[surface(a,target,trees[label],k,r) for k in [10,20,40] for r in [.5,1.]]}
  records.append(item)
 if tag in ['0-382','41-151']:plotdata[tag]=(coarse,dense)
 print(tag,'dense target',len(dense),flush=True)

fig,axs=plt.subplots(1,2,figsize=(12,5),constrained_layout=True)
for mode,ax in zip(['single','window'],axs):
 rows=[x for x in records if int(x['pair'].split('-')[1])>=375 and x['mode']==mode]
 for label in ['coarse','dense']:
  counts=[next(s['compact_planar_n'] for s in x['targets'][label]['support'] if s['k']==20 and s['max_support_radius_m']==.5) for x in rows]
  ax.plot(range(375,383),counts,'.-',label=label)
 ax.set(xlabel='Current keyframe',ylabel='Compact planar supported query points',title=mode+' (20 neighbors within0.5m)');ax.legend();ax.grid(alpha=.2)
fig.suptitle('Fixed candidate transforms; diagnostic support, not verified physical matches')
fig.savefig(O/'support-comparison.png',dpi=170);plt.close(fig)
for tag,(coarse,dense) in plotdata.items():
 fig,axs=plt.subplots(2,3,figsize=(13,8),constrained_layout=True)
 p,c=map(int,tag.split('-'));cur=read_pcd(P/f'inputs/{tag}-heldout-raw.pcd')[:,:3]
 T=np.array(next(x['matrix'] for x in analysis['results'] if x['pair']==tag and x['mode']=='single')).reshape(4,4)
 a=warp(cur,T)
 for row,(label,target) in enumerate([('0.4m target',coarse),('Dense original target',dense)]):
  for col,(i,j) in enumerate([(0,1),(0,2),(1,2)]):
   ax=axs[row,col];limits=((-1,4),(-2,3)) if i==0 else ((-2,3),(-2,3))
   def local(x):return x[(x[:,i]>=limits[0][0])&(x[:,i]<=limits[0][1])&(x[:,j]>=limits[1][0])&(x[:,j]<=limits[1][1])]
   t=local(target);b=local(a);ax.scatter(t[:,i],t[:,j],s=1,c='.65',label=label);ax.scatter(b[:,i],b[:,j],s=1,c='tab:orange',label='Same raw held-out scans')
   ax.set(xlim=limits[0],ylim=limits[1],xlabel='XYZ'[i]+' / m',ylabel='XYZ'[j]+' / m');ax.set_aspect('equal');ax.legend(fontsize=7)
 fig.suptitle(tag+': same fixed single-scan transform, target representation comparison; crop only')
 fig.savefig(O/f'{tag}-raw-surface-projections.png',dpi=160);plt.close(fig)
for name,(coarse,dense) in plotdata.items():
 write_pcd(O/(name+'-dense-target.pcd'),np.column_stack([dense,np.zeros(len(dense))]))
for path,h in inputs.items():assert sha(Path(path))==h,path
report={**protocol,'status':'DESCRIPTIVE_REVIEW_COMPLETE','records':records,'inputs_sha256':inputs,
 'all_inputs_unchanged':True,'icp_runs':0,'loop_measurement_verified':False,
 'plots':'Fixed transform and common heldout raw points, identical axes across target representations; not optimization before/after.'}
(O/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
print(json.dumps([r for r in records if r['pair']=='0-382'],indent=2),flush=True)
