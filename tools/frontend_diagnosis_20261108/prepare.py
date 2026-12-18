from pathlib import Path
import json,subprocess,shutil,hashlib
import yaml

base=Path('/home/lw/slam-research')
here=Path(__file__).resolve().parent
run=base/'results/diagnosis/corridor01-frontend-diagnosis-20261108-001'
source=base/'frontend_diagnostics/20261108-001/source'
assert (source/'scripts/fastlio_mapping_diag').is_file(),'Build must finish first'
assert not run.exists(),'Experiment already prepared; do not overwrite'
assert not subprocess.run(['docker','container','inspect',run.name+'-container'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==0,'Container name occupied'
reference=base/'results/baseline/corridor01-full-b1-20261103-001'
cfg=yaml.safe_load((reference/'config/runtime.yaml').read_text())
keys=['common','cube_side_length','feature_extract_enable','filter_size_map','filter_size_surf','mapping','max_iteration','point_filter_num','preprocess','publish','runtime_pos_log_enable','pcd_save','use_sim_time']
cfg={k:cfg[k] for k in keys}
assert cfg['preprocess']['blind']==1 and not cfg['mapping']['extrinsic_est_en']
run.mkdir(parents=True)
for n in ['raw','derived','checks','config','diagnostics','Log','PCD','ros_logs']: (run/n).mkdir()
for n in ['run.sh','ros.sh','runtime.py','analyze.py','metrics.py','README.md']:shutil.copy2(here/n,run/n)
for n in ['convert.py']:shutil.copy2(here.parent/'corridor02_p0'/n,run/n)
shutil.copy2(here.parent/'corridor01_full/export_pcd.py',run/'export_pcd.py')
shutil.copy2(here.parent/'corridor01_full/view.rviz',run/'config/view.rviz')
shutil.copy2(source/'instrumentation.json',run/'config/instrumentation.json')
shutil.copy2(reference/'config/runtime.yaml',run/'config/reference-runtime.yaml')
(run/'config/frontend.yaml').write_text(yaml.safe_dump(cfg,sort_keys=True))
inside='/run-experiment'
(run/'config/full.launch').write_text('''<launch>
 <rosparam command="load" file="/run-experiment/config/frontend.yaml"/>
 <param name="diagnostic/output_directory" value="/run-experiment/diagnostics"/>
 <node pkg="fastlio_diagnostics" type="fastlio_mapping_diag" name="laserMapping" output="screen" required="true"/>
</launch>
''')
image=subprocess.check_output(['docker','image','inspect','slam-research-fastlio-scpgo:noetic-gtsam403-v1','--format','{{.Id}}'],text=True).strip()
(run/'config/image.txt').write_text(image+'\n')
audit=json.loads((here.parent/'corridor01_full/input-audit-20261103-001.json').read_text())
(run/'config/input.json').write_text(json.dumps(audit,indent=2))
manifest={'run':str(run),'source':str(source),'baseline':str(reference),'image':image,'status':'PREPARED_NOT_RUN','window_relative_to_first_processed_scan_s':[152,157],'timestamp_note':'begin_ns/end_ns are reconstructed from frontend double timestamps, not original integer header values','estimator_configuration_equals_reference':True,'source_instrumentation':json.loads((source/'instrumentation.json').read_text())}
(run/'config/manifest.json').write_text(json.dumps(manifest,indent=2))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
files=list(p for p in run.rglob('*') if p.is_file())+list(p for p in source.rglob('*') if p.is_file())
files += [base/'fast_lio_ws/devel/lib/fast_lio/fastlio_mapping']
(run/'config/frozen.sha256').write_text(''.join(sha(p)+'  '+str(p)+'\n' for p in files))
print('PREPARED_NOT_RUN',run)
