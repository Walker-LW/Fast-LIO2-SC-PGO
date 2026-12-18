"""Counterfactual checks on recorded accepted correspondences only. No estimator run."""
from pathlib import Path
from collections import defaultdict
from itertools import combinations
import csv,json
import numpy as np
r=Path('/run-experiment');out=Path('/out');groups=defaultdict(list)
with (r/'diagnostics/correspondences.csv').open() as f:
 for v in csv.DictReader(f):
  if v['scan_id']=='1543' and v['call'] in ['1','4'] and v['reason']=='6':groups[(v['call'],v['index'])].append(v)
records=[]
for (call,index),block in groups.items():
 v=block[0];p=np.array([float(v[k]) for k in ['wx','wy','wz']]);b=np.array([float(v[k]) for k in ['bx','by','bz']]);n=np.array([float(v[k]) for k in ['nx','ny','nz']]);d=float(v['d']);q=np.array([[float(z[k]) for k in ['qx','qy','qz']] for z in block])
 records.append({'call':call,'index':index,'range':float(np.linalg.norm(b)),'r':float(v['residual']),'max_support_residual':float(np.max(np.abs(q@n+d))),'max_neighbor_distance':float(np.max(np.linalg.norm(q-p,axis=1))),'nx2':float(n[0]**2),'neighbors':q,'normal':n})
summary={'scope':'Additional rejection on already accepted, fixed recorded correspondences. No rematching, state update or accuracy measurement.', 'groups':{},'plane_consensus':{}}
for call in ['1','4']:
 rec=[v for v in records if v['call']==call];totalx=sum(v['nx2'] for v in rec)
 trials=[]
 for kind,thresholds in [('support_plane_m',[.1,.05,.02,.01]),('fifth_neighbor_m',[5**.5,1.5,1.,.5]),('source_plane_residual_cap_m',[1.,.5,.3,.2,.1])]:
  field={'support_plane_m':'max_support_residual','fifth_neighbor_m':'max_neighbor_distance','source_plane_residual_cap_m':'r'}[kind]
  for threshold in thresholds:
   kept=[v for v in rec if abs(v[field])<=threshold]
   trials.append({'kind':kind,'threshold':threshold,'accepted_near40m':sum(v['range']<=40 for v in kept),'accepted_far40m':sum(v['range']>40 for v in kept),'retained_Gtt_xx_fraction':sum(v['nx2'] for v in kept)/totalx})
 summary['groups'][call]={'accepted':len(rec),'near':sum(v['range']<=40 for v in rec),'far':sum(v['range']>40 for v in rec),'trials':trials}
 # With five points, exhaustively examine the same plane hypothesis family
 # a random sampler draws from. This is NOT a call to PCL RANSAC.
 for threshold in [.1,.05,.02,.01]:
  entries=[]
  for v in rec:
   q=v['neighbors'];hyp=[]
   for ia,ib,ic in combinations(range(len(q)),3):
    a=q[ib]-q[ia];b=q[ic]-q[ia];cross=np.cross(a,b);den=np.linalg.norm(a)*np.linalg.norm(b)
    if den==0 or np.linalg.norm(cross)<=1e-6*den:continue
    n=cross/np.linalg.norm(cross);dist=np.abs((q-q[ia])@n);count=int((dist<=threshold).sum());angle=np.degrees(np.arccos(np.clip(abs(n@v['normal']),0,1)))
    hyp.append((count,float(angle),float(np.mean(dist**2))))
   best=max((x[0] for x in hyp),default=0);full=[x for x in hyp if x[0]==5]
   entries.append({'index':v['index'],'range_m':v['range'],'best_consensus':best,'full_consensus_hypotheses':len(full),'max_normal_angle_from_original_deg_among_full_consensus':max((x[1] for x in full),default=None)})
  def stats(es):
   angles=[e['max_normal_angle_from_original_deg_among_full_consensus'] for e in es if e['max_normal_angle_from_original_deg_among_full_consensus'] is not None]
   return {'count':len(es),'all_five_can_be_inliers':sum(e['best_consensus']==5 for e in es),'full_consensus_angle_max_deg_median':float(np.median(angles)) if angles else None,'full_consensus_angle_max_deg_max':max(angles) if angles else None}
  summary['plane_consensus'][call+'_'+str(threshold)]={'threshold_m':threshold,'near40m':stats([e for e in entries if e['range_m']<=40]),'far40m':stats([e for e in entries if e['range_m']>40]),'far_entries':[e for e in entries if e['range_m']>40]}
summary['limitations']=['Thresholds are exploratory diagnostic probes, not proposed production values.', 'Only recorded accepted correspondences evaluated; new matching and filter behavior may change.', 'Exhaustive three-point hypotheses on the five recorded neighbors, not a PCL RANSAC execution.', 'Near-collinear minimal triplets rejected by relative sine tolerance 1e-6; no claim that hypotheses identify correct planes.']
(out/'threshold-review.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps({'groups':summary['groups'],'plane_consensus':{k:{kk:vv for kk,vv in v.items() if kk!='far_entries'} for k,v in summary['plane_consensus'].items()}},indent=2))
