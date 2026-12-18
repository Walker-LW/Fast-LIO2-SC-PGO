from pathlib import Path
import sys,json,shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
P=Path('/prior');O=Path('/out');OLD=Path('/previous')
shutil.copyfile(P/'libnearest.so',O/'libnearest.so');sys.path.insert(0,str(P))
from nearest import cKDTree,validate
from prepare import read_pcd,sha
validate()
meta=json.loads((O/'manifest.json').read_text());old=json.loads((P/'analysis.json').read_text());prior=[json.loads(x) for x in (P/'results/runs.jsonl').read_text().splitlines()]
rows=[json.loads(x) for x in (O/'results/runs.jsonl').read_text().splitlines()];assert len(rows)==936
assert len({(r['pair'],r['mode'],r['initial_id']) for r in rows})==936
def xyz(p):return read_pcd(p)[:,:3].astype(float)
def warp(a,T):return a@T[:3,:3].T+T[:3,3]
def diff(A,B):
 e=np.linalg.inv(A)@B;u,s,v=np.linalg.svd(e[:3,:3]);r=u@v
 return float(np.linalg.norm(e[:3,3])),float(np.degrees(np.arctan2(np.linalg.norm([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])/2,(np.trace(r)-1)/2)))
def metric(a,T,tree):
 a=a[np.linalg.norm(a,axis=1)<=40];d,_=tree.query(warp(a,T));return {'n':len(a),'mse':float(np.mean(d*d)),
 'support025_n':int(np.sum(d<=.25)),'support1_n':int(np.sum(d<=1)), 'clipped025_mse':float(np.mean(np.minimum(d,.25)**2))}
records=[];baseline_checks=[]
for p,c in meta['pairs']:
 tag=f'{p}-{c}';target=xyz(OLD/f'{tag}-target.pcd');dense=xyz(O/f'inputs/target{p}-dense.pcd');trees={'archived':cKDTree(target),'dense':cKDTree(dense)}
 clouds={m:xyz(P/f'inputs/{tag}-{m}.pcd') for m in ['single','window','heldout','outside']}
 for mode in ['single','window']:
  for setting in ['archived','r04','r02']:
   rr=[r for r in rows if r['pair']==tag and r['mode']==mode+'_'+setting];base=next(x for x in rr if x['initial_id']==0);T=np.array(base['matrix']).reshape(4,4)
   if setting=='archived':
    for r in rr:
     pr=next(x for x in prior if x['pair']==tag and x['mode']==mode and x['initial_id']==r['initial_id']);ds=abs(pr['full_fitness_m2']-r['full_fitness_m2']);assert ds<1e-6,(tag,ds);baseline_checks.append(ds)
   sensitivity=[diff(T,np.array(x['matrix']).reshape(4,4)) for x in rr]
   r={**base,'source_mode':mode,'setting':setting,'group':'terminal' if c>=375 else 'control',
      'max_initial_translation_m':max(x[0] for x in sensitivity),'max_initial_rotation_deg':max(x[1] for x in sensitivity),
      'validation':{}}
   for label,tree in trees.items():r['validation'][label]={m:metric(clouds[m],T,tree) for m in ['single','heldout','outside']}
   records.append(r)
for p,h in meta['inputs_sha256'].items():assert sha(Path(p))==h,p
aggregate={}
for mode in ['single','window']:
 for setting in ['archived','r04','r02']:
  rr=[r for r in records if r['source_mode']==mode and r['setting']==setting and r['group']=='terminal'];key=mode+'_'+setting
  aggregate[key]={'heldout_fixed_archived_mse_median':float(np.median([r['validation']['archived']['heldout']['mse'] for r in rr])),
   'heldout_fixed_dense_mse_median':float(np.median([r['validation']['dense']['heldout']['mse'] for r in rr])),
   'root_fixed_archived_mse_median':float(np.median([r['validation']['archived']['single']['mse'] for r in rr])),
   'initial_translation_max_m':max(r['max_initial_translation_m'] for r in rr),'initial_rotation_max_deg':max(r['max_initial_rotation_deg'] for r in rr)}
report={'status':'COMPLETE','aggregate':aggregate,'records':records,'archived_initial_runs_reproduced':len(baseline_checks),
 'all_inputs_unchanged':True,'new_icp_runs':936,'trusted_loop_verified':False,'limits':meta['limits']}
(O/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
fig,axs=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
for i,mode in enumerate(['single','window']):
 for setting in ['archived','r04','r02']:
  rr=[r for r in records if r['source_mode']==mode and r['setting']==setting and r['group']=='terminal']
  axs[i,0].plot(range(375,383),[r['validation']['archived']['heldout']['mse'] for r in rr],'.-',label=setting)
  axs[i,1].plot(range(375,383),[r['max_initial_translation_m'] for r in rr],'.-',label=setting)
 for j in [0,1]:axs[i,j].set(xlabel='Current keyframe',ylabel='Fixed-heldout near40 MSE / m2' if j==0 else 'Initial-pose translation spread / m',title=mode);axs[i,j].legend();axs[i,j].grid(alpha=.2)
fig.suptitle('Historical target representation comparison; unchanged source windows; no metric truth')
fig.savefig(O/'validation-comparison.png',dpi=160);plt.close(fig)
# Same original source points in all plots; express everything in historical-root coordinates.
poses0=np.loadtxt('/run/backend/odom_poses.txt').reshape(-1,3,4);poses=np.tile(np.eye(4),(len(poses0),1,1));poses[:,:3,:]=poses0
for mode in ['single','window']:
 tag='0-382';source=xyz(P/f'inputs/{tag}-{mode}.pcd');target=xyz(OLD/f'{tag}-target.pcd');fig,axs=plt.subplots(2,4,figsize=(16,8),constrained_layout=True)
 rr=[r for r in records if r['pair']==tag and r['source_mode']==mode];Ts=[np.linalg.inv(poses[0])@poses[382]]+[np.array(next(r for r in rr if r['setting']==s)['matrix']).reshape(4,4) for s in ['archived','r04','r02']]
 path=np.array([(np.linalg.inv(poses[382])@poses[j])[:3,3] for j in range(379,383)]);transformed=[warp(source,T) for T in Ts];allp=np.vstack([target]+transformed);lo=allp[:,:2].min(axis=0)-1;hi=allp[:,:2].max(axis=0)+1
 for col,(T,a,title) in enumerate(zip(Ts,transformed,['Before: frontend','After: archived target','After: rebuilt0.4','After: rebuilt0.2'])):
  path1=warp(path,T)
  for row in [0,1]:
   ax=axs[row,col];ax.scatter(target[:,0],target[:,1],s=2,c='.65');ax.scatter(a[:,0],a[:,1],s=5,c='tab:orange');ax.plot(path1[:,0],path1[:,1],'-',c='tab:blue');ax.scatter(*path1[0,:2],marker='*',c='green',s=25)
   ax.set(title=title,xlabel='X / m',ylabel='Y / m');ax.set_aspect('equal')
   ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1])) if row==0 else ax.set(xlim=(-5,6),ylim=(-5,6))
 fig.suptitle('0-382 '+mode+': identical point sets/axes; local trajectory and start; candidate registration only')
 fig.savefig(O/f'endpoint-{mode}-before-after.png',dpi=160);plt.close(fig)
verify={'runs_unique':936,'historical_reproductions':312,'input_files_rechecked':len(meta['inputs_sha256']),'trusted_loop_verified':False,
 'artifact_hashes':{str(p.relative_to(O)):sha(p) for p in O.rglob('*') if p.suffix in ['.json','.png','.jsonl','.pcd']}}
(O/'verification.json').write_text(json.dumps(verify,indent=2)+'\n')
print(json.dumps(aggregate,indent=2))
