from pathlib import Path
import tempfile,subprocess,sys,json,csv
import numpy as np
from metrics import spectrum
import rosbag,rospy
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

here=Path(__file__).resolve().parent
normal=np.array([[0,1,0],[0,0,1]]*5,float);H=np.column_stack([normal,np.zeros_like(normal)]);G=H.T@H
s=spectrum(G,len(H));assert abs(s['S'][0])<1e-12 and abs(s['u'][0])>1-1e-12
H2=np.vstack([H,[1,0,0,0,0,0]]);assert spectrum(H2.T@H2,len(H2))['S'][0]>.9
assert np.allclose(spectrum(G*3,len(H)*3)['normalized_T'],s['normalized_T'])
Q=np.array([[0,-1,0],[1,0,0],[0,0,1.]])
HQ=np.column_stack([normal@Q.T,np.zeros_like(normal)]);assert abs(spectrum(HQ.T@HQ,len(HQ))['u']@Q[:,0])>1-1e-12
Hc=np.zeros((2,6));Hc[:,0]=1;Hc[:,3]=1;assert np.linalg.norm(spectrum(Hc.T@Hc,2)['S'])<1e-12
with tempfile.TemporaryDirectory() as td:
 root=Path(td);run=root/'run';base=Path('/baseline');base.mkdir(exist_ok=True)
 for n in ['diagnostics','raw','derived','config']: (run/n).mkdir(parents=True)
 (base/'derived').mkdir(exist_ok=True);(base/'raw').mkdir(exist_ok=True)
 subprocess.run(['/test-logger',str(run/'diagnostics')],check=True)
 with (run/'diagnostics/frames.csv').open() as f:frames=list(csv.DictReader(f))
 lines=[]
 for v in frames:
  if v['status']=='updated':
   ns=int(v['end_ns']);lines.append('%d.%09d '%divmod(ns,10**9)+' '.join(v['post_'+k] for k in ['px','py','pz','qx','qy','qz','qw']))
 for p in [run/'derived/trajectory.tum',base/'derived/trajectory.tum']:p.write_text('\n'.join(lines)+'\n')
 (run/'config/input.json').write_text(json.dumps({'selected':{'/livox/avia/lidar':{'last_header_ns':int(frames[-1]['begin_ns'])+100000000}}}))
 for p in [run/'raw/cloud_0.bag',base/'raw/cloud_0.bag']:
  with rosbag.Bag(str(p),'w') as bag:
   for v in frames[1:]:
    ns=int(v['end_ns']);msg=create_cloud_xyz32(Header(stamp=rospy.Time(*divmod(ns,10**9)),frame_id='camera_init'),[(0,0,0),(1,1,0),(2,0,0)])
    bag.write('/cloud_registered',msg,msg.header.stamp)
 Path('/run-experiment').symlink_to(run,target_is_directory=True)
 subprocess.run(['python3',str(here/'runtime.py'),'end'],check=True)
 subprocess.run(['python3',str(here/'analyze.py'),str(run)],check=True)
 report=json.loads((run/'derived/diagnosis/report.json').read_text());assert report['all_invalid_scans']==1 and report['invalid_observation_calls']==1
 assert report['all_numeric_pose_components_exactly_equal'] and report['map_preview']['paired_scans']==1
 assert (run/'derived/diagnosis/local-correspondences.png').exists()
 print('PASS: analytic corridor/endpoint/rotation/repetition/coupling; actual C++ logs including zero-observation path; analysis+plots end to end')
