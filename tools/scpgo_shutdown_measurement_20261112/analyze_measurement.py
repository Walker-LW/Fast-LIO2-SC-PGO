from pathlib import Path
import json,hashlib,csv
import numpy as np
O=Path('/out');R=Path('/original')
rows=[json.loads(s) for s in (O/'measurement.jsonl').read_text().splitlines()];assert len(rows)==152
online=json.loads((O/'selected-online.json').read_text());previous={(r['previous'],r['current']):r for r in online}
baseline=[r for r in rows if r['group']!=2 and r['gate_m']==2 and r['seed']==0];assert len(baseline)==62
def stats(a):
 a=np.asarray([v for v in a if v is not None],float);a=a[np.isfinite(a)]
 return dict(n=len(a),**dict(zip(['min','median','p95','max'],map(float,np.quantile(a,[0,.5,.95,1]))))) if len(a) else dict(n=0)
reproduction=[]
for r in baseline:
 a=previous[(r['previous'],r['current'])]
 reproduction.append(dict(previous=r['previous'],current=r['current'],source_equal=r['source_n']==a['source_n'],target_equal=r['target_n']==a['target_n'],online_mse=a['full_mse'],rebuilt_mse=r['full_mse'],absolute_mse_difference=abs(r['full_mse']-a['full_mse']),same_accept=r['accepted_original_rule']==a['formal_accepted']))
groups=[]
for gate in [2,5,10,20]:
 for seed in [0,1]:
  rs=[r for r in rows if r['group']==1 and r['gate_m']==gate and r['seed']==seed];assert len(rs)==10
  groups.append(dict(gate_m=gate,seed='identity' if seed==0 else 'odometry',n=len(rs),accepted=sum(r['accepted_original_rule'] for r in rs),full_mse_m2=stats([r['full_mse'] for r in rs]),fixed2_support=stats([r['fixed2_n']/r['source_n'] for r in rs]),reciprocal2_source_fraction=stats([r['reciprocal2_n']/r['source_n'] for r in rs]),odom_translation_disagreement_m=stats([r['odom_disagreement_translation_m'] for r in rs]),odom_rotation_disagreement_rad=stats([r['odom_disagreement_rotation_rad'] for r in rs])))
cons=json.loads((O/'recorded-consistency.json').read_text())
cons_stats={k:{name:stats([r[name] for r in rs]) for name in ['translation_m','rotation_rad']} for k,rs in cons.items()}
controls=[]
for seed in [0,1]:
 rs=[r for r in rows if r['group']==2 and r['seed']==seed];assert len(rs)==10
 controls.append(dict(seed=seed,n=len(rs),accepted=sum(r['accepted_original_rule'] for r in rs),full_mse_m2=stats([r['full_mse'] for r in rs]),odom_translation_disagreement_m=stats([r['odom_disagreement_translation_m'] for r in rs])))
protected=json.loads((O/'protected-before.json').read_text())
for rel,h in protected.items():assert hashlib.sha256((R/rel).read_bytes()).hexdigest()==h,rel
report=dict(status='EXPLORATORY_OFFLINE_MEASUREMENT_VALIDATION',runs=152,source='FINAL_OPTIMIZED_POSE_RECONSTRUCTION_NOT_EXACT_ONLINE_REPLAY',protected_files_unchanged=len(protected),baseline=dict(pairs=62,source_count_equal=sum(r['source_equal'] for r in reproduction),target_count_equal=sum(r['target_equal'] for r in reproduction),same_acceptance=sum(r['same_accept'] for r in reproduction),mse_absolute_difference=stats([r['absolute_mse_difference'] for r in reproduction])),final_window=groups,local_controls=controls,recorded_measurement_consistency=cons_stats)
(O/'report.json').write_text(json.dumps(report,indent=2));(O/'baseline-reconstruction.json').write_text(json.dumps(reproduction,indent=2))
with (O/'final-window-summary.csv').open('w',newline='') as f:
 w=csv.writer(f);w.writerow(['gate_m','seed','pairs','accepted_original_rule','median_full_mse_m2','median_fixed2_support','median_odom_disagreement_m'])
 for g in groups:w.writerow([g['gate_m'],g['seed'],g['n'],g['accepted'],g['full_mse_m2']['median'],g['fixed2_support']['median'],g['odom_translation_disagreement_m']['median']])
print(json.dumps(report,indent=2))
