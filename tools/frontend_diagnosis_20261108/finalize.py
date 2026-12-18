"""Finalize preparation before any user execution; never revise a used experiment."""
from pathlib import Path
import shutil,hashlib,json,subprocess
base=Path('/home/lw/slam-research');here=Path(__file__).resolve().parent
run=base/'results/diagnosis/corridor01-frontend-diagnosis-20261108-001'
assert not (run/'checks/actions.log').exists(),'Experiment used: do not revise'
source=base/'frontend_diagnostics/20261108-001/source'
for n in ['runtime.py','analyze.py','metrics.py','README.md']:shutil.copy2(here/n,run/n)
pkg=base/'fast_lio_ws/src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/fast_lio2'
files=[p for p in run.rglob('*') if p.is_file() and p.name!='frozen.sha256' and p.parent.name!='checks']
files += [p for p in source.rglob('*') if p.is_file()]
files += [p for folder in ['src','include'] for p in (pkg/folder).rglob('*') if p.is_file() and p.suffix in ['.h','.hpp','.cpp']]
files += [base/'fast_lio_ws/devel/lib/fast_lio/fastlio_mapping']
(run/'config/frozen.sha256').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p)+'\n' for p in files))
print('Finalized unused prepared experiment; source dependencies frozen; no runtime actions')
