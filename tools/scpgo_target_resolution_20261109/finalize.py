from pathlib import Path
import json,hashlib,shutil
O=Path(__file__).resolve().parent;project=O.parent.parent;N=project/'tools/scpgo_normal_stability_20261109';repo=Path('/home/lw/slam-research/fast_lio_ws/src/M3DGR')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
mapping={'/prior':project/'tools/scpgo_shortwindow_20261108','/run':Path('/home/lw/slam-research/results/scpgo/scpgo-corridor01-20261106-002')}
count=0
for p in [N/'report.json',O/'manifest.json']:
 data=json.loads(p.read_text())
 for name,h in data['inputs_sha256'].items():
  for prefix,base in mapping.items():
   if name.startswith(prefix+'/'):src=base/name[len(prefix)+1:];break
  else:raise ValueError(name)
  assert sha(src)==h,name;count+=1
for base,n in [(O,936),(O/'safe',624)]:
 rows=[json.loads(l) for l in (base/'results/runs.jsonl').read_text().splitlines()]
 assert len(rows)==n and len({(r['pair'],r['mode'],r['initial_id']) for r in rows})==n
 assert all(len(r['matrix'])==16 for r in rows)
verify=json.loads((O/'safe/verification.json').read_text())
for name,h in verify['artifact_hashes'].items():assert sha(O/'safe'/name)==h,name
val=json.loads((O/'safe/voxel-validation.json').read_text());assert len(val)==10
assert all(r['pcl_fallback_exact_dense'] for r in val if r['setting']=='r02')
assert all(r['centroid_max_nn_difference_m']<.001 for r in val if r['setting']=='r04')
(O/'execution-validity.json').write_text(json.dumps({'initial936_runs_retained':True,'initial_r02_treatment_valid':False,'reason':'All5PCL0.2targets exactly equal dense input following integer-grid-overflow fallback.',
 'primary_valid_comparison':'safe/report.json','safe_runs':624,'same_sparse_operator_both_resolutions':True,'source_resolution_changed':False,'production_changed':False},indent=2)+'\n')
state=json.loads((O/'sync-state.json').read_text())
for name,h in state.items():assert sha(repo/name) in [h,sha(project/name)],name+' concurrent edit'
for name in state:shutil.copyfile(project/name,repo/name);assert sha(project/name)==sha(repo/name)
synced=[]
for folder in [N,O]:
 dest=repo/'tools'/folder.name;dest.mkdir(exist_ok=True)
 for p in folder.iterdir():
  if p.suffix not in ['.py','.cpp','.sh','.md']:continue
  assert not (dest/p.name).exists() or sha(dest/p.name)==sha(p),str(dest/p.name)
  shutil.copyfile(p,dest/p.name);assert sha(p)==sha(dest/p.name);synced.append(folder.name+'/'+p.name)
audit={'status':'PASS','date':'2026-11-09','input_hashes_rechecked':count,'initial_runs':936,'valid_sparse_runs':624,'archived_runs_reproduced':312,
 'source_docs_synced':synced,'git_committed_or_pushed':False,'trusted_loop_verified':False,
 'artifact_hashes':{str(p.relative_to(O)):sha(p) for p in O.rglob('*') if p.suffix in ['.json','.jsonl','.png','.pcd']},
 'normal_report_sha256':sha(N/'report.json')}
(O/'completion-audit.json').write_text(json.dumps(audit,indent=2)+'\n')
print(json.dumps({k:v for k,v in audit.items() if k not in ['artifact_hashes','source_docs_synced']},indent=2))
