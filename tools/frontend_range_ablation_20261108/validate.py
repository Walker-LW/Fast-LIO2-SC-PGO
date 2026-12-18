from pathlib import Path
import json,subprocess,yaml
import roslaunch.config,roslib.packages
r=Path('/run-experiment');cfg=roslaunch.config.load_config_default([str(r/'config/full.launch')],11311)
manifest=json.loads((r/'config/manifest.json').read_text())
assert cfg.params['/observation/max_range_m'].value==50.
assert cfg.params['/experiment/range_target_begin_ns'].value==str(manifest['target_begin_ns'])
def flatten(d,prefix=''):
 result={}
 for k,v in d.items():
  key=prefix+'/'+k
  if isinstance(v,dict):result.update(flatten(v,key))
  else:result[key]=v
 return result
expected=yaml.safe_load(Path('/reference/config/frontend.yaml').read_text());new=yaml.safe_load((r/'config/frontend.yaml').read_text());other={k:v for k,v in new.items() if k not in ['observation','experiment']};assert other==expected
for k,v in flatten(new).items():assert cfg.params[k].value==v
assert roslib.packages.find_node('fastlio_diagnostics','fastlio_mapping_diag')==['/diag/scripts/fastlio_mapping_diag']
assert len(cfg.nodes)==1 and cfg.nodes[0].type=='fastlio_mapping_diag'
assert 'not found' not in subprocess.check_output(['ldd','/diag/scripts/fastlio_mapping_diag'],text=True)
print('PASS: actual launch, 50m and one target timestamp, all reference settings unchanged, diagnostic executable and libraries. No node started.')
