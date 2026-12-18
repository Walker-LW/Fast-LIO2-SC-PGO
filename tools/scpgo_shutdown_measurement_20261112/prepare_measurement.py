from pathlib import Path
import json,hashlib
import numpy as np
R=Path('/original');O=Path('/out');O.mkdir(exist_ok=True)
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
closed=json.loads((R/'checks/closed.json').read_text())
for rel,h in closed['saved_sha256'].items():assert sha(R/rel)==h,rel
protected={str(p.relative_to(R)):sha(p) for p in [R/'checks/closed.json',R/'config/manifest.json',R/'diagnostics/backend.jsonl',*[R/rel for rel in closed['saved_sha256']]]}
(O/'protected-before.json').write_text(json.dumps(protected,indent=2))
events=[json.loads(s) for s in (R/'diagnostics/backend.jsonl').read_text().splitlines()]
icp=[r for r in events if r['event']=='icp'];assert len(icp)==191
first={};accepted=set()
for r in icp:
 pair=(r['previous'],r['current']);first.setdefault(pair,r)
 if r['formal_accepted']:accepted.add(pair)
end={(r['previous'],r['current']) for r in icp if r['current']>=270}
assert len(accepted)==52 and len(end)==10
selection=sorted(accepted|end);assert len(selection)==62
with (O/'pairs.txt').open('w') as f:
 for p,c in selection:f.write(f'{p} {c} 25 {int((p,c) in end)}\n')
 for p,c in sorted(end):f.write(f'{c-1} {c} 0 2\n')
(O/'selected-online.json').write_text(json.dumps([first[x] for x in selection],indent=2))
poses=np.loadtxt(R/'backend/odom_poses.txt').reshape(-1,3,4)
def T(i):return np.vstack([poses[i],np.array([0.,0.,0.,1.])])
def discrepancy(a,b):
 e=np.linalg.inv(a)@b
 return dict(translation_m=float(np.linalg.norm(e[:3,3])),rotation_rad=float(np.arccos(np.clip((np.trace(e[:3,:3])-1)/2,-1,1))))
# Transforms are pFromCurrent. Two measurements sharing p imply current1FromCurrent2.
cross=[]
for p in sorted({p for p,c in accepted}):
 rows=sorted([first[(pp,c)] for pp,c in accepted if pp==p],key=lambda r:r['current'])
 for a,b in zip(rows,rows[1:]):
  c1,c2=a['current'],b['current']
  predicted=np.linalg.inv(np.array(a['matrix_current_to_history']).reshape(4,4))@np.array(b['matrix_current_to_history']).reshape(4,4)
  odom=np.linalg.inv(T(c1))@T(c2)
  cross.append(dict(previous=p,current1=c1,current2=c2,**discrepancy(predicted,odom)))
repeat=[]
for pair in sorted(first):
 rs=[r for r in icp if (r['previous'],r['current'])==pair]
 for r in rs[1:]:repeat.append(dict(previous=pair[0],current=pair[1],**discrepancy(np.array(rs[0]['matrix_current_to_history']).reshape(4,4),np.array(r['matrix_current_to_history']).reshape(4,4))))
(O/'recorded-consistency.json').write_text(json.dumps(dict(same_anchor_adjacent_current=cross,repeated_pair_variation=repeat),indent=2))
print('MEASUREMENT_INPUTS_FROZEN: 62 main pairs + 10 single-scan controls; 152 ICP runs',flush=True)
