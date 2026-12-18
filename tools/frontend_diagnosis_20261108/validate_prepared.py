from pathlib import Path
import subprocess
import roslaunch.config,roslib.packages,yaml
r=Path('/run-experiment')
cfg=roslaunch.config.load_config_default([str(r/'config/full.launch')],11311)
assert len(cfg.nodes)==1 and cfg.nodes[0].package=='fastlio_diagnostics' and cfg.nodes[0].type=='fastlio_mapping_diag'
paths=roslib.packages.find_node('fastlio_diagnostics','fastlio_mapping_diag');assert paths==['/diag/scripts/fastlio_mapping_diag'],paths
reference=yaml.safe_load((r/'config/frontend.yaml').read_text())
def flatten(d,prefix=''):
 result={}
 for k,v in d.items():
  key=prefix+'/'+k
  if isinstance(v,dict):result.update(flatten(v,key))
  else:result[key]=v
 return result
for k,v in flatten(reference).items():assert cfg.params[k].value==v,k
assert cfg.params['/diagnostic/output_directory'].value=='/run-experiment/diagnostics'
links=subprocess.check_output(['ldd','/diag/scripts/fastlio_mapping_diag'],text=True)
assert 'not found' not in links,links
print('PASS: actual launch expansion, unchanged reference configuration, unique diagnostic executable resolution; no nodes started')
