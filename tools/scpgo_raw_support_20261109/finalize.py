from pathlib import Path
import hashlib,json,shutil
O=Path(__file__).resolve().parent;project=O.parent.parent;repo=Path('/home/lw/slam-research/fast_lio_ws/src/M3DGR')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
data=json.loads((O/'report.json').read_text());assert len(data['records'])==24
mapping={'/prior':project/'tools/scpgo_shortwindow_20261108','/previous':project/'tools/scpgo_terminal_diagnosis_20261106','/run':Path('/home/lw/slam-research/results/scpgo/scpgo-corridor01-20261106-002')}
for name,h in data['inputs_sha256'].items():
 for prefix,root in mapping.items():
  if name.startswith(prefix+'/'):p=root/name[len(prefix)+1:];break
 else:raise ValueError(name)
 assert sha(p)==h,name
state=json.loads((O/'sync-state.json').read_text())
for name,h in state.items():assert sha(repo/name) in [h,sha(project/name)],name+' concurrent change'
dest=repo/'tools'/O.name;small=[p for p in O.iterdir() if p.suffix in ['.py','.sh','.md']]
for p in small:assert not (dest/p.name).exists() or sha(dest/p.name)==sha(p)
for name in state:shutil.copyfile(project/name,repo/name);assert sha(project/name)==sha(repo/name)
dest.mkdir(exist_ok=True)
for p in small:shutil.copyfile(p,dest/p.name);assert sha(p)==sha(dest/p.name)
audit={'status':'FINAL_AUDIT_PASS','date':'2026-11-09','input_files_rechecked':len(data['inputs_sha256']),
 'pair_transform_combinations':24,'neighbor_conditions_per_combination':6,'new_icp_runs':0,'trusted_loop_obtained':False,
 'sources_docs_synced':True,'git_committed_or_pushed':False,
 'output_hashes':{p.name:sha(p) for p in O.iterdir() if p.suffix in ['.json','.png','.pcd']},
 'bytes':sum(p.stat().st_size for p in O.iterdir() if p.is_file())}
(O/'verification.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2)+'\n');print(json.dumps({k:v for k,v in audit.items() if k!='output_hashes'},indent=2))
