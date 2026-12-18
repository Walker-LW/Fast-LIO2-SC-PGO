from pathlib import Path
import json,hashlib,difflib,subprocess,shutil
H=Path('/mnt/d/projects/fast-lio2-learning/tools/scpgo_shutdown_measurement_20261112');O=H/'results'
repo=Path('/home/lw/slam-research/fast_lio_ws/src/M3DGR');new=Path('/home/lw/slam-research/indoor_candidates/shutdown-20261112-001')
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
checked=[];authorized_changes=[]
for tag in ['01','02']:
 r=Path('/home/lw/slam-research/results/scpgo')/('scpgo-corridor'+tag+'-indoor-b-'+('20261110' if tag=='01' else '20261111')+'-001')
 m=json.loads((r/'config/manifest.json').read_text());c=Path(m['candidate_host'])
 for rel,h in m['frozen'].items():assert sha(r/rel)==h, str(r/rel);checked.append(str(r/rel))
 for rel,h in m['candidate_files'].items():assert sha(c/rel)==h, str(c/rel);checked.append(str(c/rel))
 for rel,h in m.get('protected_files',m.get('protected_originals',{})).items():
  if rel==str(repo/'baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO/src/laserPosegraphOptimization.cpp'):
   backup=(H/'canonical-before.cpp').read_text().replace('\n','\r\n').encode()
   assert hashlib.sha256(backup).hexdigest()==h,'Original source backup must match old frozen hash'
   authorized_changes.append(dict(path=rel,frozen_before_sha256=h,authorized_after_sha256=sha(Path(rel)),reason='User-authorized lifecycle fix; original manifest remains unchanged.'))
  else:assert sha(Path(rel))==h,rel;checked.append(rel)
latest=sorted(new.joinpath('checks').glob('lifecycle-*/report.json'),key=lambda p:p.parent.name)[-1]
report=json.loads(latest.read_text());assert len(report)==6 and all(r['pass_'] for r in report)
(O/'lifecycle-report.json').write_text(latest.read_text())
(O/'lifecycle-logs').mkdir(exist_ok=True)
for d in latest.parent.iterdir():
 if d.is_dir():
  for file in ['console.log','diagnostics/backend.jsonl']:
   f=d/file
   if f.exists():shutil.copy2(f,O/'lifecycle-logs'/(d.name+'-'+f.name))
manifest=dict(image='sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5',canonical_repository=str(repo),candidate=str(new),historical_unchanged_checks=len(checked),all_historical_data_candidates_and_binaries_unchanged=True,authorized_source_changes=authorized_changes,lifecycle_tests=6,lifecycle_report_source=str(latest),binaries={})
for rel in ['build_backend/pgo_indoor','build_canonical/alaserPGO']:manifest['binaries'][str(new/rel)]=sha(new/rel)
for name,path in [('canonical',repo/'baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO/src/laserPosegraphOptimization.cpp'),('diagnostic',new/'backend/src/laserPosegraphOptimization.cpp')]:
 before=(H/(name+'-before.cpp')).read_text();after=path.read_text()
 (H/(name+'.patch')).write_text(''.join(difflib.unified_diff(before.splitlines(True),after.splitlines(True),fromfile=str(path)+'.before',tofile=str(path))))
 manifest[name]=dict(path=str(path),before_normalized_sha256=hashlib.sha256(before.encode()).hexdigest(),after_file_sha256=sha(path))
for rel in ['CMakeLists.txt','package.xml']:
 path=repo/'baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO'/rel
 before=subprocess.check_output(['git','-C',str(repo),'show','HEAD:baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO/'+rel])
 (H/('canonical-before-'+rel.replace('.','_'))).write_bytes(before)
 (H/(rel+'.patch')).write_text(''.join(difflib.unified_diff(before.decode().replace('\r\n','\n').splitlines(True),path.read_text().splitlines(True),fromfile=str(path)+'.before',tofile=str(path))))
for n in ['build-backend.log','build-canonical.log','cmake-backend.log','cmake-canonical.log']:shutil.copy2(new/'checks'/n,O/n)
manifest['protocol_sha256']=sha(H/'PROTOCOL.md')
(O/'execution-manifest.json').write_text(json.dumps(manifest,indent=2))
print(json.dumps(manifest,indent=2))
