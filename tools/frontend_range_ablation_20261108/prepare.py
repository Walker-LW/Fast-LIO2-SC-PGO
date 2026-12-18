from pathlib import Path
import csv,json,hashlib,subprocess,shutil
import yaml
base=Path('/home/lw/slam-research');here=Path(__file__).resolve().parent;oldtools=here.parent/'frontend_diagnosis_20261108'
source=base/'frontend_diagnostics/range-20261108-001/source';old=base/'results/diagnosis/corridor01-frontend-diagnosis-20261108-001'
run=base/'results/diagnosis/corridor01-observation-range50-target-20261108-001'
assert (source/'scripts/fastlio_mapping_diag').is_file();assert not run.exists()
with (old/'diagnostics/frames.csv').open() as f:target=next(v for v in csv.DictReader(f) if v['scan_id']=='1543')
ns=int(target['begin_ns']);cfg=yaml.safe_load((old/'config/frontend.yaml').read_text())
cfg['observation']={'max_range_m':50.};cfg['experiment']={'range_target_begin_ns':str(ns)}
run.mkdir()
for name in ['raw','derived','checks','config','diagnostics','Log','PCD','ros_logs']:(run/name).mkdir()
for name in ['ros.sh','convert.py','export_pcd.py','metrics.py']:shutil.copy2(old/name,run/name)
for name in ['compare.py','README.md']:shutil.copy2(here/name,run/name)
analyze=(old/'analyze.py').read_text()
analyze=analyze.replace("int(o[k]) for k in ['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','accepted']", "int(o[k]) for k in ['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','accepted','range_rejected']")
analyze=analyze.replace("['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected']", "['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','range_rejected']")
analyze=analyze.replace("vmin=1,vmax=6", "vmin=1,vmax=7").replace('reason codes 1..6','reason codes 1..7')
(run/'analyze.py').write_text(analyze)
runner=(old/'run.sh').read_text().replace('corridor01-frontend-diagnosis-20261108-001','corridor01-observation-range50-target-20261108-001').replace('frontend_diagnostics/20261108-001/source','frontend_diagnostics/range-20261108-001/source')
runner=runner.replace('-v "$run:/run-experiment"', '-v "$base/results/diagnosis/corridor01-frontend-diagnosis-20261108-001:/reference:ro" '+chr(92)+chr(10)+'   -v "$run:/run-experiment"')
# Keep the same default 15s exit allowance for a comparable first run; do not mask prior shutdown issue.
runner=runner.replace('analyze) ros python3 /run-experiment/analyze.py /run-experiment ;;', 'analyze) ros python3 /run-experiment/analyze.py /run-experiment && ros python3 /run-experiment/compare.py /run-experiment ;;')
(run/'run.sh').write_text(runner)
runtime=(old/'runtime.py').read_text();(run/'runtime.py').write_text(runtime)
for name in ['full.launch','view.rviz','input.json','image.txt']:shutil.copy2(old/'config'/name,run/'config'/name)
(run/'config/frontend.yaml').write_text(yaml.safe_dump(cfg))
(run/'config/manifest.json').write_text(json.dumps({'status':'PREPARED_NOT_RUN','run':str(run),'source':str(source),'reference':str(old),'parameter':'observation/max_range_m','value_m':50.,'target_scan_id':1543,'target_begin_ns':ns,'activation_tolerance_ns':1000,'scope':'one target scan; zero target time in policy means all scans, unused here','original_estimator_config_unchanged_except_observation_policy':True},indent=2))
files=[p for p in run.rglob('*') if p.is_file()]+[p for p in source.rglob('*') if p.is_file()]
pkg=base/'fast_lio_ws/src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/fast_lio2'
files += [p for folder in ['src','include'] for p in (pkg/folder).rglob('*') if p.is_file() and p.suffix in ['.cpp','.hpp','.h']]
files += [base/'fast_lio_ws/devel/lib/fast_lio/fastlio_mapping',old/'derived/trajectory.tum',old/'diagnostics/frames.csv',old/'diagnostics/observations.csv']
(run/'config/frozen.sha256').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p)+'\n' for p in files))
print('PREPARED_NOT_RUN',run)
