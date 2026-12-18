"""Post hoc diagnostic decomposition; no new registration or parameter selection."""
from pathlib import Path
import json
import numpy as np
from nearest import cKDTree
from prepare import read_pcd,sha
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
O=Path('/out');P=Path('/previous')
report=json.loads((O/'analysis.json').read_text());meta=json.loads((O/'manifest.json').read_text())
def apply(a,T):return a@T[:3,:3].T+T[:3,3]
def measure(a,T,tree):
    d,idx=tree.query(apply(a,T));inside=d<=1
    return {'n':len(a),'within1_n':int(inside.sum()),'within1_unique_target_n':len(np.unique(idx[inside])),
      'mse':float(np.mean(d*d)) if len(d) else None,
      'within1_mse':float(np.mean(d[inside]**2)) if inside.any() else None,
      'clipped025_mse':float(np.mean(np.minimum(d,.25)**2)) if len(d) else None,
      'clipped05_mse':float(np.mean(np.minimum(d,.5)**2)) if len(d) else None}
decomp=[];profiles=[]
for p,c in meta['pairs']:
 tag=f'{p}-{c}';target=read_pcd(P/f'{tag}-target.pcd')[:,:3];tree=cKDTree(target)
 common=read_pcd(O/f'inputs/{tag}-single.pcd')[:,:3];common=common[np.linalg.norm(common,axis=1)<=40]
 for mode in ['single','window']:
  r=next(r for r in report['results'] if r['pair']==tag and r['mode']==mode);T=np.array(r['matrix']).reshape(4,4)
  a=read_pcd(O/f'inputs/{tag}-{mode}.pcd')[:,:3];norm=np.linalg.norm(a,axis=1)
  record={'pair':tag,'mode':mode,'all':measure(a,T,tree),'bands':{}}
  for name,mask in [('le4',norm<=4),('4to40',(norm>4)&(norm<=40)),('gt40',norm>40)]:record['bands'][name]=measure(a[mask],T,tree)
  decomp.append(record)
  if c>=375:
   for axis in range(3):
    vals=[]
    for off in [-1,-.5,-.25,-.1,0,.1,.25,.5,1]:
     U=T.copy();U[axis,3]+=off;vals.append({'offset_m':off,**measure(common,U,tree)})
    profiles.append({'pair':tag,'mode':mode,'axis_target_xyz':axis,'fixed_points':'original single source range<=40m, same points at every shift','values':vals})
supp={'status':'POST_HOC_DESCRIPTIVE_ONLY','reason':'Some conditional local-normal diagnostics have insufficient planar support; use rematched fixed-axis costs without asserting a weak axis.',
 'decomposition':decomp,'profiles':profiles,'normal_estimate_limits':'Ten-neighbor target normals at 0.4m may mix surfaces. Failure of diagnostic plane screening is not proof of physical unobservability.',
 'interpretation_limits':'Range bands describe new geometry exposure; no new filter, re-registration or tuned acceptance rule. Low cost over a shift does not identify truth.'}
(O/'support-and-profiles.json').write_text(json.dumps(supp,indent=2,allow_nan=False)+'\n')
tag='0-382';target=read_pcd(P/f'{tag}-target.pcd')[:,:3];common=read_pcd(O/f'inputs/{tag}-heldout.pcd')[:,:3]
fig,axs=plt.subplots(2,3,figsize=(13,8),constrained_layout=True)
for row,mode in enumerate(['single','window']):
 r=next(r for r in report['results'] if r['pair']==tag and r['mode']==mode);T=np.array(r['matrix']).reshape(4,4);a=apply(common,T)
 for col,(i,j,xlim,ylim) in enumerate([(0,1,(-1,4),(-2,3)),(0,2,(-1,4),(-2,3)),(1,2,(-2,3),(-2,3))]):
  ax=axs[row,col];ax.scatter(target[:,i],target[:,j],s=7,c='.65',label='Fixed historical target');ax.scatter(a[:,i],a[:,j],s=13,c='tab:orange',label='Same held-out points')
  ax.set(xlim=xlim,ylim=ylim,xlabel='XYZ'[i]+' / m',ylabel='XYZ'[j]+' / m',title=mode+' transform');ax.set_aspect('equal');ax.legend(fontsize=7)
fig.suptitle('Endpoint 0-382: identical held-out point set, display crop only; no independent metric truth')
fig.savefig(O/'endpoint-heldout-projections.png',dpi=160);plt.close(fig)
fig,axs=plt.subplots(1,3,figsize=(13,4),constrained_layout=True)
for mode in ['single','window']:
 for axis,ax in enumerate(axs):
  r=next(x for x in profiles if x['pair']==tag and x['mode']==mode and x['axis_target_xyz']==axis)
  ax.plot([x['offset_m'] for x in r['values']],[x['mse'] for x in r['values']],'.-',label=mode)
  ax.set(xlabel='Translation along target '+'XYZ'[axis]+' / m',ylabel='Common-root near40 MSE / m2');ax.grid(alpha=.2);ax.legend()
fig.suptitle('Endpoint rematched cost profiles; descriptive perturbations, not re-optimized estimates')
fig.savefig(O/'endpoint-cost-profiles.png',dpi=160);plt.close(fig)
# Preserve initial verification; supplement lists both final scripts and diagnostic outputs.
v=json.loads((O/'verification.json').read_text())
for p,h in meta['inputs_sha256'].items():assert sha(Path(p))==h,p
(O/'final-verification.json').write_text(json.dumps({'original_inputs_and_production_unchanged':True,'raw_runs_sha256':sha(O/'results/runs.jsonl'),
 'original_verification_sha256':sha(O/'verification.json'),'script_changes_since_freeze':{p.name:{'frozen':meta['scripts_sha256'].get(p.name),'final':sha(p)} for p in O.iterdir() if p.suffix in ['.py','.cpp','.sh'] and meta['scripts_sha256'].get(p.name)!=sha(p)},
 'deviations':['SciPy absent: replaced before extraction by existing PCL nearest-neighbor wrapper and explicit quaternion algebra.','After all336registrations, renamed nearest.so to libnearest.so to avoid Python import collision. No point sets/registration settings/results changed.','Post hoc range decomposition and fixed-axis profiles added after insufficient local normal support observed; no new acceptance thresholds or registrations.'],
 'artifacts_sha256':{str(p.relative_to(O)):sha(p) for p in O.rglob('*') if p.is_file() and p.suffix in ['.json','.csv','.png','.jsonl','.pcd']}},indent=2)+'\n')
print(json.dumps([r for r in decomp if r['pair']==tag],indent=2))
