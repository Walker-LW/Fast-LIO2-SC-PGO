"""Exercise frozen start shell with a fake docker command; launch nothing."""
from pathlib import Path
import tempfile,shutil,subprocess,os
base=Path('/home/lw/slam-research/results/diagnosis/corridor01-observation-range50-target-20261108-001')
with tempfile.TemporaryDirectory() as td:
 root=Path(td);run=root/base.name;run.mkdir();(run/'checks').mkdir();shutil.copytree(base/'config',run/'config');shutil.copy2(base/'run.sh',run/'run.sh')
 bins=root/'bin';bins.mkdir();docker=bins/'docker'
 docker.write_text('''#!/usr/bin/python3
import sys,json
a=sys.argv[1:]
if a[:2]==['ps','-q']:pass
elif a[0]=='run':
 assert '+' not in a
 assert a.count('-v')==10,a
 mounts=[a[i+1] for i,v in enumerate(a) if v=='-v']
 assert any(v.endswith(':/reference:ro') and 'corridor01-frontend-diagnosis' in v for v in mounts),mounts
 assert any(v.endswith(':/diag:ro') and 'range-20261108-001' in v for v in mounts),mounts
 assert '--network' in a and a[a.index('--network')+1]=='none'
 assert a[-2:]==['-c','exec sleep infinity'],a
 print('FAKE_DOCKER_ARGUMENTS_VALID_NO_CONTAINER_CREATED')
elif a[0]=='inspect':print('{}')
else:raise RuntimeError(a)
''');docker.chmod(0o755)
 env=dict(os.environ,PATH=str(bins)+':'+os.environ['PATH'],DISPLAY=':0')
 result=subprocess.run(['bash',str(run/'run.sh'),'start'],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
 assert result.returncode==0,result.stdout
 assert 'FAKE_DOCKER_ARGUMENTS_VALID' in result.stdout
 assert not (base/'checks/actions.log').exists()
 print('PASS: actual frozen start command arguments and mounts; docker mocked; formal experiment remains unused')
