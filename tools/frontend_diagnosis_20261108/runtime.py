from pathlib import Path
import sys,json,csv,os,xmlrpc.client
from decimal import Decimal
import yaml
import rosgraph
r=Path('/run-experiment')
if sys.argv[1]=='ready':
 m=rosgraph.Master('/frontend_diagnostic_ready');pub,sub,_=m.getSystemState();pub=dict(pub);sub=dict(sub)
 expected=yaml.safe_load((r/'config/frontend.yaml').read_text())
 for k,v in expected.items():assert m.getParam('/'+k)==v,('parameter',k)
 assert m.getParam('/diagnostic/output_directory')==str(r/'diagnostics')
 for t in ['/Odometry','/path','/cloud_registered','/cloud_registered_body']:assert '/laserMapping' in pub.get(t,[]),t
 for t,n in [('/livox/avia/lidar','/laserMapping'),('/livox/avia/imu','/laserMapping'),('/Odometry','/record_pose'),('/cloud_registered','/record_cloud')]:assert n in sub.get(t,[]),(t,n)
 uri=m.lookupNode('/laserMapping');code,_,pid=xmlrpc.client.ServerProxy(uri).getPid('/frontend_diagnostic_ready');assert code==1
 assert os.readlink('/proc/%d/exe'%pid)=='/diag/scripts/fastlio_mapping_diag'
 assert not any('PGO' in n or 'posegraph' in n.lower() for names in pub.values() for n in names)
 for n in ['frames.csv','observations.csv','correspondences.csv']:assert (r/'diagnostics'/n).exists(),n
 (r/'config/runtime.yaml').write_text(yaml.safe_dump(m.getParam('/')))
 (r/'checks/ready.ok').write_text('Correct diagnostic binary, parameters, graph and log outputs verified\n')
 print('PASS: diagnostic binary + reference parameters + recorders; press play manually next')
else:
 with (r/'diagnostics/frames.csv').open() as f:rows=list(csv.DictReader(f))
 assert rows,'No diagnostic scans yet'
 last=rows[-1];meta=json.loads((r/'config/input.json').read_text())
 baseline_last=Path('/baseline/derived/trajectory.tum').read_text().splitlines()[-1].split()[0]
 target=int(Decimal(baseline_last)*1000000000)
 gap=abs(int(last['end_ns'])-target)/1e9
 assert gap<.001,('Baseline output tail not reached; keep player running or inspect coverage',gap)
 assert last['status']=='updated',last
 print('BASELINE_TAIL_REACHED: scan',last['scan_id'],'end-time difference to baseline s',gap,'calls',last['observation_calls'])
 print('Baseline itself ends about 0.101 s before the last raw scan end; this check does not claim every raw scan was updated.')
 print('Stop algorithm first; keep player clock running until it exits. Then close recorders, RViz, player.')
