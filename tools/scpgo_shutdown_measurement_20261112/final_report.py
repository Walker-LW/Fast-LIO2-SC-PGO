from pathlib import Path
import json,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
O=Path('/out');R=Path('/original')
rows=[json.loads(s) for s in (O/'influence.jsonl').read_text().splitlines()];assert len(rows)==100
def stats(a):return dict(zip(['min','median','max'],map(float,np.quantile(a,[0,.5,1]))))
report={}
for name,rs in [('end_identity2',[r for r in rows if r['group']==1 and r['gate_m']==2 and r['seed']==0]),('local_identity2',[r for r in rows if r['group']==2 and r['seed']==0]),('local_odometry2',[r for r in rows if r['group']==2 and r['seed']==1])]:
 assert len(rs)==10
 report[name]={k:stats([r[k] for r in rs]) for k in ['source_n','full_mse','largest_one_error_share','largest_five_percent_error_share','nn_median_m','nn_p95_m','range_max_m','over100m_points','over100m_error_share']}
(O/'influence-summary.json').write_text(json.dumps(report,indent=2))
main=json.loads((O/'report.json').read_text());groups=main['final_window']
fig,axes=plt.subplots(1,2,figsize=(11,4.1))
for seed,label,color in [('identity','Identity initial guess','#2878B5'),('odometry','Odometry initial guess','#C85A17')]:
 gs=[r for r in groups if r['seed']==seed]
 axes[0].plot([g['gate_m'] for g in gs],[g['full_mse_m2']['median'] for g in gs],marker='o',label=label,color=color)
axes[0].set(xlabel='ICP correspondence distance (m)',ylabel='Median full-source fitness (m²)',xticks=[2,5,10,20]);axes[0].set_yscale('log');axes[0].legend(fontsize=8);axes[0].grid(alpha=.2)
axes[0].set_title('10 fixed final-window pairs: 0/10 accepted in every setting',fontsize=9)
es=sorted([r for r in rows if r['group']==1 and r['gate_m']==2 and r['seed']==0],key=lambda r:r['current'])
x=np.arange(10);far=np.array([r['over100m_error_share'] for r in es])
axes[1].bar(x,100*far,label='Source range >100 m',color='#C85A17');axes[1].bar(x,100*(1-far),bottom=100*far,label='Source range ≤100 m',color='#2878B5')
axes[1].set(xticks=x,xticklabels=[r['current'] for r in es],xlabel='Current keyframe index',ylabel='Share of total squared NN error (%)',ylim=(0,100));axes[1].legend(fontsize=8,loc='lower center')
axes[1].set_title('Identity / 2 m: where the full-score error comes from',fontsize=9)
fig.suptitle('Corridor02 B — exploratory reconstruction using final optimized poses',fontsize=11)
fig.text(.5,.015,'No ground truth; reconstruction differs from online pose snapshots. Far returns are observed, not automatically labelled invalid.',ha='center',fontsize=8)
fig.tight_layout(rect=(0,.05,1,.93));fig.savefig(O/'measurement-summary.png',dpi=170);fig.savefig(O/'measurement-summary.pdf');plt.close(fig)
protected=json.loads((O/'protected-before.json').read_text())
for rel,h in protected.items():assert hashlib.sha256((R/rel).read_bytes()).hexdigest()==h,rel
(O/'protected-after.json').write_text(json.dumps(dict(files=len(protected),all_unchanged=True,sha256=protected),indent=2))
print(json.dumps(report,indent=2))
