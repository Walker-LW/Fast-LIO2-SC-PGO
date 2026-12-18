from pathlib import Path
import sys,json
import numpy as np
sys.path.insert(0,'/prior')
from prepare import read_pcd,write_pcd,sha
O=Path('/out');P=Path('/prior');R=Path('/run')
assert not (O/'manifest.json').exists()
meta=json.loads((P/'manifest.json').read_text());inputs={};records=[]
protocol={'date':'2026-11-09','question':'Does historical target resolution improve fixed-source loop measurements?',
 'pairs':meta['pairs'],'treatments':['archived0.4','rebuilt0.4','rebuilt0.2'],
 'contrast':'Primary rebuilt0.4 vs rebuilt0.2 uses identical dense historical aggregate and voxel operator; archived target is representation-reconstruction control.',
 'fixed':'Previous single/window sources unchanged; 5m ICP gate,100iterations,eps1e-6,RANSAC0,13initials; no source/downstream threshold/normal-weight modification.',
 'warning':'Rebuilt targets aggregate raw frames then voxel once, archived uses per-scan0.4 then submap0.4; archived-to-rebuilt differences are not resolution-only.',
 'validation':'Same heldout/outside/root query point sets evaluated against fixed archived target across all treatments; also report common dense-target metrics. Candidate-specific target fitness not compared as common-point score.',
 'stopping':'12pairs*2sources*3targets*13initials=936ICP; no additional voxel values or selecting best initial.',
 'limits':['No independent metric truth','Repeated structures can fit incorrect places','Common fixed target evaluation is representation-dependent','Original frontend used for submap assembly, not truth']}
(O/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n');(O/'inputs').mkdir();(O/'results').mkdir()
pose=R/'backend/odom_poses.txt';inputs[str(pose)]=sha(pose);a=np.loadtxt(pose).reshape(-1,3,4);poses=np.tile(np.eye(4),(len(a),1,1));poses[:,:3,:]=a
for t in poses:
 u,s,v=np.linalg.svd(t[:3,:3]);t[:3,:3]=u@np.diag([1,1,np.linalg.det(u@v)])@v
for p in sorted(set(p for p,c in meta['pairs'])):
 clouds=[]
 for j in range(max(0,p-25),min(len(poses),p+26)):
  f=R/f'backend/Scans/{j:06d}.pcd';inputs[str(f)]=sha(f);a=read_pcd(f).copy();T=np.linalg.inv(poses[p])@poses[j];a[:,:3]=a[:,:3]@T[:3,:3].T+T[:3,3];clouds.append(a)
 write_pcd(O/f'inputs/target{p}-dense.pcd',np.concatenate(clouds))
for p,c in meta['pairs']:
 for mode in ['single','window','heldout','outside']:
  f=P/f'inputs/{p}-{c}-{mode}.pcd';inputs[str(f)]=sha(f)
(O/'pairs.txt').write_text(''.join(f'{p} {c}\n' for p,c in meta['pairs']))
(O/'manifest.json').write_text(json.dumps({**protocol,'inputs_sha256':inputs},indent=2)+'\n')
