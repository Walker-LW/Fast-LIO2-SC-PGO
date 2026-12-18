"""Paired normal stability at fixed candidate correspondences, no registration."""
import sys,json,ctypes as ct
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,'/prior')
from prepare import read_pcd,sha
O=Path('/out');P=Path('/prior');R=Path('/run');lib=ct.CDLL('/prior/libnearest.so');ptr=ct.c_void_p
lib.make_tree.argtypes=[ptr,ct.c_int];lib.make_tree.restype=ptr;lib.query_tree.argtypes=[ptr,ptr,ct.c_int,ct.c_int,ptr,ptr];lib.query_tree.restype=ct.c_int;lib.free_tree.argtypes=[ptr]
class Tree:
 def __init__(self,a):
  a=np.ascontiguousarray(a,dtype='f4');self.h=lib.make_tree(a.ctypes.data,len(a))
 def query(self,a,k):
  a=np.ascontiguousarray(a,dtype='f4');d=np.empty((len(a),k),'f4');i=np.empty((len(a),k),'i4');assert lib.query_tree(self.h,a.ctypes.data,len(a),k,d.ctypes.data,i.ctypes.data)==0
  return np.sqrt(d.astype(float)),i
 def __del__(self):lib.free_tree(self.h)
def warp(a,T):return a@T[:3,:3].T+T[:3,3]
def rigid(T):
 t=T.copy();u,s,v=np.linalg.svd(T[:3,:3]);t[:3,:3]=u@np.diag([1,1,np.linalg.det(u@v)])@v;return t
def angle(a,b):return np.degrees(np.arccos(np.clip(abs(np.sum(a*b,axis=-1)),0,1)))
def stats(a):return dict(zip(['min','median','p90','max'],map(float,np.quantile(a,[0,.5,.9,1])))) if len(a) else None
def normals(q,cloud,tree):
 d,idx=tree.query(q,41);N=[];valid=[]
 # Exclude nearest point in both source and target to avoid source self-match asymmetry.
 for k in [10,20,40]:
  pts=cloud[idx[:,1:k+1]];z=pts-pts.mean(axis=1)[:,None,:];lam,V=np.linalg.eigh(z.transpose(0,2,1)@z/k)
  N.append(V[:,:,0]);valid.append((lam[:,0]/np.maximum(lam[:,1],1e-15)<.1)&(lam[:,1]/np.maximum(lam[:,2],1e-15)>.05)&(d[:,k]<=.5))
 N=np.array(N);valid=np.array(valid);spread=np.maximum.reduce([angle(N[0],N[1]),angle(N[0],N[2]),angle(N[1],N[2])])
 return N,valid,spread,d[:,0]
assert not (O/'report.json').exists()
protocol={'date':'2026-11-09','question':'Are local source/target normals stable across neighborhood sizes at existing candidate transforms?',
 'fixed':'12pairs, original single/window candidates and raw temporal windows unchanged. NoICP or production updates.',
 'settings':{'neighbors':[10,20,40],'exclude_nearest':True,'support_radius_m':.5,'planarity_ratio_max':.1,'transverse_ratio_min':.05,'nearest_target_max_m':1.},
 'outputs':'All-scale planar support; unsigned normal angle spread; source-target angle; per-query evidence. Continuous stats, no calibrated normal-angle acceptor.',
 'limits':['Conditional on candidate correspondences, not physical truth','Neighbors depend on density and scan correlation','Query sets differ across modes; do not compare as paired pointwise samples','No independent pose/correspondence truth'],
 'stopping':'One descriptive pass. No window/threshold search or registration.'}
(O/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
meta=json.loads((P/'manifest.json').read_text());old=json.loads((P/'analysis.json').read_text());inputs={}
def read(p):inputs[str(p)]=sha(p);return read_pcd(p)[:,:3].astype(float)
posefile=R/'backend/odom_poses.txt';inputs[str(posefile)]=sha(posefile);a=np.loadtxt(posefile).reshape(-1,3,4);poses=np.tile(np.eye(4),(len(a),1,1));poses[:,:3,:]=a;poses=np.array([rigid(t) for t in poses]);results=[]
inputs[str(P/'manifest.json')]=sha(P/'manifest.json');inputs[str(P/'analysis.json')]=sha(P/'analysis.json')
for p,c in meta['pairs']:
 tag=f'{p}-{c}';target=np.concatenate([warp(read(R/f'backend/Scans/{j:06d}.pcd'),np.linalg.inv(poses[p])@poses[j]) for j in range(max(0,p-25),min(len(poses),p+26))]);tt=Tree(target)
 for mode in ['single','window']:
  source=read(P/f'inputs/{tag}-{mode}-raw.pcd');queries=read(P/f'inputs/{tag}-{mode}.pcd');queries=queries[np.linalg.norm(queries,axis=1)<=40]
  T=np.array(next(x['matrix'] for x in old['results'] if x['pair']==tag and x['mode']==mode)).reshape(4,4)
  ns,vs,ss,_=normals(queries,source,Tree(source));nt,vt,st,dist=normals(warp(queries,T),target,tt)
  ns=ns@T[:3,:3].T;pair_angle=angle(ns[1],nt[1]);near=dist<=1;all_s=vs.all(axis=0);all_t=vt.all(axis=0);both=near&all_s&all_t
  row={'pair':tag,'mode':mode,'n':len(queries),'within1_n':int(near.sum()),'source20_planar_n':int(vs[1].sum()),'target20_near_planar_n':int((vt[1]&near).sum()),
    'allscale_source_n':int(all_s.sum()),'allscale_target_near_n':int((all_t&near).sum()),'allscale_both_near_n':int(both.sum()),
    'source_spread_on_both_deg':stats(ss[both]),'target_spread_on_both_deg':stats(st[both]),'source_target20_angle_on_both_deg':stats(pair_angle[both]),
    'diagnostic_counts_both_spreads_le10deg':int((both&(ss<=10)&(st<=10)).sum()),
    'queries':[{'index':i,'within1':bool(near[i]),'source_planar':vs[:,i].tolist(),'target_planar':vt[:,i].tolist(),
       'source_spread_deg':float(ss[i]),'target_spread_deg':float(st[i]),'source_target_angle_deg':float(pair_angle[i])} for i in range(len(queries))]}
  results.append(row)
 print(tag,'checked',flush=True)
fig,axs=plt.subplots(1,2,figsize=(12,4),constrained_layout=True)
for mode,ax in zip(['single','window'],axs):
 rr=[r for r in results if int(r['pair'].split('-')[1])>=375 and r['mode']==mode];xx=np.arange(8)
 ax.plot(xx,[r['n'] for r in rr],'.-',label='Near40 queries');ax.plot(xx,[r['allscale_both_near_n'] for r in rr],'.-',label='Planar at all3scales on both sides');ax.plot(xx,[r['diagnostic_counts_both_spreads_le10deg'] for r in rr],'.-',label='Also normal spread<=10deg (diagnostic)')
 ax.set(xticks=xx,xticklabels=range(375,383),xlabel='Current keyframe',ylabel='Query count',title=mode);ax.legend(fontsize=7);ax.grid(alpha=.2)
fig.suptitle('Raw source/target normal stability at fixed existing candidates; no loop truth certificate')
fig.savefig(O/'normal-stability.png',dpi=170);plt.close(fig)
for path,h in inputs.items():assert sha(Path(path))==h,path
(O/'report.json').write_text(json.dumps({**protocol,'status':'COMPLETE','results':results,'inputs_sha256':inputs,'all_inputs_unchanged':True,'new_icp_runs':0,'trusted_loop_verified':False},indent=2,allow_nan=False)+'\n')
print(json.dumps([{k:v for k,v in r.items() if k!='queries'} for r in results],indent=2),flush=True)
