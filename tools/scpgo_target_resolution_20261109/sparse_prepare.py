"""Protocol amendment: overflow-free sparse centroids, retain failed PCL outputs."""
from pathlib import Path
import sys,json
import numpy as np
sys.path.insert(0,'/prior')
from prepare import read_pcd,write_pcd,sha
from nearest import cKDTree
O=Path('/out');S=O/'safe';assert not S.exists();(S/'inputs').mkdir(parents=True);(S/'results').mkdir()
meta=json.loads((O/'manifest.json').read_text());(S/'manifest.json').write_text(json.dumps({**meta,
 'amendment':'PCL0.2 overflow fallback invalidates intended treatment. Both rebuilt resolutions now use identical sparse centroid operator. No range removal, original936runs retained.',
 'stopping':'12pairs*2sources*2resolutions*13initials=624runs; no more resolutions.'},indent=2)+'\n')
validation=[]
for p in sorted(set(p for p,c in meta['pairs'])):
 a=read_pcd(O/f'inputs/target{p}-dense.pcd')
 for label,step in [('r04',.4),('r02',.2)]:
  keys=np.floor(a[:,:3]*np.float32(1/np.float32(step))).astype(np.int64)
  _,inv=np.unique(keys,axis=0,return_inverse=True);counts=np.bincount(inv)
  cent=np.column_stack([np.bincount(inv,weights=a[:,j])/counts for j in range(4)]).astype('f4')
  write_pcd(S/f'inputs/target{p}-{label}.pcd',cent)
  pcl=read_pcd(O/f'inputs/target{p}-{label}.pcd')
  item={'root':p,'setting':label,'dense_n':len(a),'sparse_n':len(cent),'pcl_n':len(pcl),'pcl_fallback_exact_dense':bool(np.array_equal(a,pcl))}
  if label=='r04' and not item['pcl_fallback_exact_dense']:
   d,_=cKDTree(pcl[:,:3]).query(cent[:,:3]);item['centroid_max_nn_difference_m']=float(d.max());assert len(cent)==len(pcl) and d.max()<.001,item
  validation.append(item)
(S/'voxel-validation.json').write_text(json.dumps(validation,indent=2)+'\n')
src=(O/'probe.cpp').read_text().replace('"/out/results/runs.jsonl"','"/out/safe/results/runs.jsonl"')
src=src.replace('auto dense=read("/out/inputs/target"+std::to_string(p)+"-dense.pcd");','')
src=src.replace('std::string("archived"),std::string("r04"),std::string("r02")','std::string("r04"),std::string("r02")')
start=src.index('auto target=setting==');end=src.index('\n',start)
src=src[:start]+'auto target=read("/out/safe/inputs/target"+std::to_string(p)+"-"+setting+".pcd");'+src[end:]
src=src.replace('if(setting!="archived")pcl::io::savePCDFileBinary("/out/inputs/target"+std::to_string(p)+"-"+setting+".pcd",*target);','')
(S/'probe.cpp').write_text(src)
analysis=(O/'analyze.py').read_text().replace("O=Path('/out');OLD", "O=Path('/out/safe');OLD")
analysis=analysis.replace('assert len(rows)==936','assert len(rows)==624').replace('})==936','})==624')
analysis=analysis.replace("O/f'inputs/target{p}-dense.pcd'","Path('/out')/f'inputs/target{p}-dense.pcd'")
analysis=analysis.replace("['archived','r04','r02']","['r04','r02']")
analysis=analysis.replace("Ts=[np.linalg.inv(poses[0])@poses[382]]+", "Ts=[np.linalg.inv(poses[0])@poses[382],np.array(next(r['matrix'] for r in old['results'] if r['pair']==tag and r['mode']==mode)).reshape(4,4)]+")
analysis=analysis.replace("'new_icp_runs':936","'new_icp_runs':624").replace("'runs_unique':936","'runs_unique':624").replace("'historical_reproductions':312","'historical_reproductions':0")
analysis=analysis.replace("'icp_runs'", "'icp_runs'")
(S/'analyze.py').write_text(analysis)
print(json.dumps(validation,indent=2))
