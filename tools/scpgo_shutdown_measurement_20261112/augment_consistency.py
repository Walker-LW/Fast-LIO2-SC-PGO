from pathlib import Path
import json,numpy as np
R=Path('/original');O=Path('/out')
cons=json.loads((O/'recorded-consistency.json').read_text())
online={(r['previous'],r['current']):np.array(r['matrix_current_to_history']).reshape(4,4) for r in json.loads((O/'selected-online.json').read_text())}
poses=np.loadtxt(R/'backend/odom_poses.txt').reshape(-1,3,4)
key={r['index']:r['time_s'] for r in [json.loads(x) for x in (R/'diagnostics/backend.jsonl').read_text().splitlines()] if r['event']=='keyframe'}
for r in cons['same_anchor_adjacent_current']:
 p,a,b=r['previous'],r['current1'],r['current2'];ta=np.vstack([poses[a],[0,0,0,1]]);tb=np.vstack([poses[b],[0,0,0,1]])
 measured=np.linalg.inv(online[p,a])@online[p,b];reference=np.linalg.inv(ta)@tb
 r.update(current_index_gap=b-a,delta_time_s=key[b]-key[a],odometry_movement_m=float(np.linalg.norm(reference[:3,3])),measurement_implied_movement_m=float(np.linalg.norm(measured[:3,3])))
def stats(a):return dict(n=len(a),**dict(zip(['min','median','max'],map(float,np.quantile(a,[0,.5,1])))))
# Post-hoc interpretation stratum; all 22 comparisons remain available.
adj=[r for r in cons['same_anchor_adjacent_current'] if r['current_index_gap']==1]
cons['posthoc_strict_consecutive_index_summary']={k:stats([r[k] for r in adj]) for k in ['translation_m','rotation_rad','odometry_movement_m','measurement_implied_movement_m','delta_time_s']}
(O/'recorded-consistency-augmented.json').write_text(json.dumps(cons,indent=2))
print(json.dumps(cons['posthoc_strict_consecutive_index_summary'],indent=2))
