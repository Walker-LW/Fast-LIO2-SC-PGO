"""Common-point validation and conditional geometry diagnostics, no truth labels."""
from pathlib import Path
import json,csv
import numpy as np
from nearest import cKDTree,validate
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from prepare import read_pcd,sha

O=Path('/out');P=Path('/previous')
def apply(a,T):return a@T[:3,:3].T+T[:3,3]
def angle(R):
    u,s,v=np.linalg.svd(R);r=u@np.diag([1,1,np.linalg.det(u@v)])@v
    return float(np.arctan2(np.linalg.norm([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])/2,(np.trace(r)-1)/2)*180/np.pi)
def difference(A,B):
    e=np.linalg.inv(A)@B
    return {'translation_m':float(np.linalg.norm(e[:3,3])),'rotation_deg':angle(e[:3,:3])}
def metrics(a,T,target):
    d,ids=cKDTree(target).query(apply(a,T));near=np.linalg.norm(a,axis=1)<=40
    result={'n':len(d),'full_mse_m2':float(np.mean(d*d)), 'near40_n':int(near.sum()),'near40_mse_m2':float(np.mean(d[near]**2)),
            'median_m':float(np.median(d)),'p90_m':float(np.quantile(d,.9))}
    for g in [.25,.5,1.]:
      m=d<=g;result[f'within_{g}m']={'n':int(m.sum()),'ratio':float(m.mean()),'unique_targets':len(np.unique(ids[m])),
                'mse_m2':float(np.mean(d[m]**2)) if m.any() else None,'clipped_mse_m2':float(np.mean(np.minimum(d,g)**2))}
    return result
def geometry(source,T,target):
    a=apply(source,T);tree=cKDTree(target);d,ids=tree.query(a)
    mask=d<=1.;a=a[mask];ids=ids[mask]
    if len(a)<6:return {'supported':False}
    _,nb=tree.query(target[ids],k=10);cloud=target[nb];q=cloud-cloud.mean(axis=1)[:,None,:]
    cov=q.transpose(0,2,1)@q/10.;lam,V=np.linalg.eigh(cov);normal=V[:,:,0]
    # Diagnostic planar support only, NOT a production acceptance rule.
    reliable=(lam[:,0]/np.maximum(lam[:,1],1e-12)<.1)&(lam[:,1]/np.maximum(lam[:,2],1e-12)>.05)
    a=a[reliable];normal=normal[reliable]
    if len(a)<6:return {'supported':False,'diagnostic_planar_n':len(a)}
    rot=np.cross(a,normal);trans=normal
    U,s,_=np.linalg.svd(rot,full_matrices=False);rank=np.sum(s>s[0]*1e-8)
    B=trans-U[:,:rank]@(U[:,:rank].T@trans);S=B.T@B
    ev,E=np.linalg.eigh(S);weak=E[:,0]
    profiles=[]
    for offset in [-1.,-.5,-.25,-.1,0.,.1,.25,.5,1.]:
      change=T.copy();change[:3,3]+=weak*offset
      profiles.append({'offset_m':offset,'metrics':metrics(source,change,target)})
    return {'supported':True,'diagnostic_planar_n':len(a),'translation_schur_eigenvalues':ev.tolist(),'weak_direction_target':weak.tolist(),
            'eigen_ratio':float(max(ev[0],0)/max(ev[-1],1e-12)),'rematched_weak_direction_profile':profiles,
            'limit':'Point-to-plane diagnostic with selected estimated normals; not PCL point-to-point Hessian, not full observability/covariance.'}

validate()
meta=json.loads((O/'manifest.json').read_text());rows=[json.loads(l) for l in (O/'results/runs.jsonl').read_text().splitlines()]
assert len(rows)==336,len(rows)
old=json.loads(Path('/distance/summary.json').read_text())['results']
old={(r['pair'],r['gate_m']):r for r in old}
checks=[]; results=[]; allruns=[]; cache={}
for p,c in meta['pairs']:
    tag=f'{p}-{c}';target=read_pcd(P/f'{tag}-target.pcd')[:,:3]
    clouds={kind:read_pcd(O/'inputs'/f'{tag}-{kind}.pcd')[:,:3] for kind in ['single','window','heldout','outside']}
    original=read_pcd(P/f'{tag}-source.pcd')[:,:3]
    assert np.array_equal(original,clouds['single']),tag+' rebuilt single differs'
    rr=[r for r in rows if r['pair']==tag]
    for r in rr:
      T=np.array(r['matrix']).reshape(4,4);assert np.linalg.norm(T[:3,:3].T@T[:3,:3]-np.eye(3))<1e-4
      if r['mode']=='archived':
        previous=old[(tag,r['gate_m'])];ds=abs(r['full_fitness_m2']-previous['full_fitness_m2'])
        assert ds<1e-6,(tag,ds)
        checks.append({'pair':tag,'gate':r['gate_m'],'score_abs_difference':ds})
      else:
        base=next(x for x in rr if x['mode']==r['mode'] and x['initial_id']==0);Tb=np.array(base['matrix']).reshape(4,4)
        r['difference_from_identity_result']=difference(Tb,T)
        r['heldout']=metrics(clouds['heldout'],T,target);allruns.append(r)
    for mode in ['single','window']:
      r=next(x for x in rr if x['mode']==mode and x['initial_id']==0);T=np.array(r['matrix']).reshape(4,4)
      variants=[x for x in allruns if x['pair']==tag and x['mode']==mode]
      out={**r,'group':'terminal' if c>=375 else 'control',
           'training':metrics(clouds[mode],T,target),'common_root':metrics(clouds['single'],T,target),
           'heldout':metrics(clouds['heldout'],T,target),'outside':metrics(clouds['outside'],T,target),
           'geometry':geometry(clouds[mode],T,target),
           'initial_sensitivity':{'translation_max_m':max(x['difference_from_identity_result']['translation_m'] for x in variants),
               'rotation_max_deg':max(x['difference_from_identity_result']['rotation_deg'] for x in variants),
               'all_converged':all(x['converged'] for x in variants)},
           'production_rule_pass':bool(r['converged'] and r['full_fitness_m2']<=.3)}
      results.append(out)
    cache[tag]=(target,clouds)
poses=np.loadtxt('/run/backend/odom_poses.txt').reshape(-1,3,4)
transforms=np.tile(np.eye(4),(len(poses),1,1));transforms[:,:3,:]=poses
temporal=[]
for mode in ['single','window']:
 for (pa,ca),(pb,cb) in zip(meta['pairs'][:7],meta['pairs'][1:8]):
    a=next(x for x in results if x['pair']==f'{pa}-{ca}' and x['mode']==mode)
    b=next(x for x in results if x['pair']==f'{pb}-{cb}' and x['mode']==mode)
    A=transforms[pa]@np.array(a['matrix']).reshape(4,4);B=transforms[pb]@np.array(b['matrix']).reshape(4,4)
    dl=np.linalg.inv(A)@B;do=np.linalg.inv(transforms[ca])@transforms[cb]
    rec={'mode':mode,'current_pair':[ca,cb],**difference(do,dl),'loop_implied_motion_m':float(np.linalg.norm(dl[:3,3])),
         'odom_motion_m':float(np.linalg.norm(do[:3,3]))}
    ma=next(x for x in meta['records'] if x['current']==ca);mb=next(x for x in meta['records'] if x['current']==cb)
    rec['shared_training_scans']=len(set(ma['groups']['window']['stamps_ns'])&set(mb['groups']['window']['stamps_ns']))
    temporal.append(rec)

summary={}
for mode in ['single','window']:
    items=[r for r in results if r['group']=='terminal' and r['mode']==mode]
    tt=[r for r in temporal if r['mode']==mode]
    summary[mode]={'terminal_n':len(items),'production_rule_pass_n':sum(r['production_rule_pass'] for r in items),
       'source_n_median':float(np.median([r['source_n'] for r in items])),
       'common_root_near40_mse_median':float(np.median([r['common_root']['near40_mse_m2'] for r in items])),
       'heldout_near40_mse_median':float(np.median([r['heldout']['near40_mse_m2'] for r in items])),
       'outside_near40_mse_median':float(np.median([r['outside']['near40_mse_m2'] for r in items])),
       'initial_translation_max_m':max(r['initial_sensitivity']['translation_max_m'] for r in items),
       'initial_rotation_max_deg':max(r['initial_sensitivity']['rotation_max_deg'] for r in items),
       'temporal_translation_median_m':float(np.median([r['translation_m'] for r in tt])),
       'temporal_translation_max_m':max(r['translation_m'] for r in tt)}
report={'status':'OFFLINE_COMPARISON_COMPLETE_NOT_A_TRUTH_CERTIFICATE','run_count':len(rows),'reproduction':checks,
        'single_source_exact_reproduction':True,'summary':summary,'results':results,'temporal':temporal,
        'limits':meta['limits'],'measurement_accepted_for_graph':False}
(O/'analysis.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
(O/'sensitivity.json').write_text(json.dumps(allruns,indent=2,allow_nan=False)+'\n')
with (O/'metrics.csv').open('w',newline='') as f:
    fields=['pair','mode','group','source_n','full_fitness_m2','root_mse_m2','heldout_mse_m2','outside_mse_m2','initial_max_translation_m','initial_max_rotation_deg']
    w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
    for r in results:w.writerow({**{k:r[k] for k in fields[:5]},'root_mse_m2':r['common_root']['near40_mse_m2'],
      'heldout_mse_m2':r['heldout']['near40_mse_m2'],'outside_mse_m2':r['outside']['near40_mse_m2'],
      'initial_max_translation_m':r['initial_sensitivity']['translation_max_m'],'initial_max_rotation_deg':r['initial_sensitivity']['rotation_max_deg']})
# Common fixed current point set in every before/after panel. Display crop only.
plotmeta={}
for tag in ['0-382','0-380','41-151','135-287']:
    target,clouds=cache[tag];p,c=map(int,tag.split('-'))
    s=clouds['window'];Ts=np.array(next(r for r in results if r['pair']==tag and r['mode']=='single')['matrix']).reshape(4,4)
    Tw=np.array(next(r for r in results if r['pair']==tag and r['mode']=='window')['matrix']).reshape(4,4)
    od=np.linalg.inv(transforms[p])@transforms[c]
    displays=[od,Ts,Tw];names=['Before: saved frontend poses','After: single-scan measurement','After: short-window measurement']
    source_root=next(r for r in meta['records'] if r['current']==c)
    trajectory=[]
    # Original aggregation trajectory relative root is not stored separately; use selected keyframe segment for display.
    for j in range(max(0,c-3),c+1):trajectory.append((np.linalg.inv(transforms[c])@transforms[j])[:3,3])
    trajectory=np.array(trajectory)
    local=(-5,6,-5,6)
    combined=np.vstack([target]+[apply(s,T) for T in displays]);lo=np.min(combined[:,:2],axis=0);hi=np.max(combined[:,:2],axis=0)
    fig,axs=plt.subplots(2,3,figsize=(15,9),constrained_layout=True)
    for k,T in enumerate(displays):
      a=apply(s,T);traj=apply(trajectory,T)
      for row in [0,1]:
        ax=axs[row,k];ax.scatter(target[:,0],target[:,1],s=1,c='.65',label='Fixed historical target')
        ax.scatter(a[:,0],a[:,1],s=3,c='tab:orange',label='Same current-window points')
        ax.plot(traj[:,0],traj[:,1],'-',color='tab:blue',lw=1,label='Local trajectory');ax.scatter(*traj[0,:2],s=24,c='green',marker='*',label='Trajectory start')
        ax.set_aspect('equal');ax.set(xlabel='Historical-root X / m',ylabel='Y / m',title=names[k])
        if row==0:ax.set(xlim=(lo[0]-1,hi[0]+1),ylim=(lo[1]-1,hi[1]+1))
        else:ax.set(xlim=local[:2],ylim=local[2:])
        ax.legend(fontsize=6)
    fig.suptitle(f'{tag}: identical point sets and axes, no display alignment; transforms are candidates, not verified truth')
    fig.savefig(O/f'{tag}-before-after.png',dpi=150);plt.close(fig)
    plotmeta[tag]={'source_n':len(s),'target_n':len(target),'full_xy_bounds':[lo.tolist(),hi.tolist()],'local_xy_bounds':local,'sampling':'all points','source_file':f'inputs/{tag}-window.pcd','target_file':str(P/f'{tag}-target.pcd')}
fig,axs=plt.subplots(1,3,figsize=(14,4),constrained_layout=True)
for mode in ['single','window']:
 rr=[r for r in results if r['group']=='terminal' and r['mode']==mode];xx=range(375,383)
 axs[0].plot(xx,[r['heldout']['near40_mse_m2'] for r in rr],'.-',label=mode)
 axs[1].plot(xx,[r['initial_sensitivity']['translation_max_m'] for r in rr],'.-',label=mode)
 tt=[r for r in temporal if r['mode']==mode];axs[2].plot(range(376,383),[r['translation_m'] for r in tt],'.-',label=mode)
for ax,title,y in zip(axs,['Held-out common points','Sensitivity to initial pose','Neighbor transform disagreement'],['Near40 MSE / m2','Maximum translation spread / m','Translation discrepancy / m']):
 ax.set(title=title,xlabel='Current keyframe',ylabel=y);ax.grid(alpha=.2);ax.legend()
fig.savefig(O/'terminal-validation.png',dpi=160);plt.close(fig)
(O/'plot-metadata.json').write_text(json.dumps(plotmeta,indent=2)+'\n')
# Verify every original file including production binaries after work.
for p,h in meta['inputs_sha256'].items():assert sha(Path(p))==h,p
(O/'verification.json').write_text(json.dumps({'all_input_hashes_unchanged':True,'archived_score_reproductions':len(checks),
    'rebuilt_single_clouds_exact':12,'runs':len(rows),'production_modified':False,'frontend_replayed':False,'factor_graph_run':False,
    'output_sha256':{str(p.relative_to(O)):sha(p) for p in O.rglob('*') if p.is_file() and p.suffix in ['.json','.csv','.png','.jsonl','.pcd']}},indent=2)+'\n')
print(json.dumps(summary,indent=2),flush=True)
