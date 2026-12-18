from pathlib import Path
import tempfile,subprocess,csv,json,shutil
import numpy as np
import rosbag,rospy
from std_msgs.msg import Header
from sensor_msgs.msg import PointField
from sensor_msgs.point_cloud2 import create_cloud
here=Path('/tools-range');template=Path('/tools-old')
with tempfile.TemporaryDirectory() as td:
 root=Path(td);old=root/'reference';new=root/'new'
 for folder,cap in [(old,'0'),(new,'50')]:
  for name in ['diagnostics','derived','raw','config']:(folder/name).mkdir(parents=True)
  subprocess.run(['/fixture',str(folder/'diagnostics'),cap],check=True)
  with (folder/'diagnostics/frames.csv').open() as f:fs=list(csv.DictReader(f))
  lines=[]
  fields=[PointField(n,i*4,PointField.FLOAT32,1) for i,n in enumerate(['x','y','z','intensity'])]
  with rosbag.Bag(str(folder/'raw/cloud_0.bag'),'w') as bag:
   for v in fs:
    ns=int(v['end_ns']);lines.append('%d.%09d '%divmod(ns,10**9)+' '.join(v['post_'+k] for k in ['px','py','pz','qx','qy','qz','qw']))
    for topic,frame in [('/cloud_registered','camera_init'),('/cloud_registered_body','body')]:
     msg=create_cloud(Header(stamp=rospy.Time(*divmod(ns,10**9)),frame_id=frame),fields,[(10,0,0,1),(60,0,0,2)])
     bag.write(topic,msg,msg.header.stamp)
  (folder/'derived/trajectory.tum').write_text('\n'.join(lines)+'\n')
  (folder/'config/input.json').write_text(json.dumps({'selected':{'/livox/avia/lidar':{'last_header_ns':int(fs[-1]['begin_ns'])}}}))
 target=1000100000000
 (new/'config/manifest.json').write_text(json.dumps({'target_scan_id':2,'target_begin_ns':target}))
 Path('/reference').symlink_to(old,target_is_directory=True);Path('/baseline').symlink_to(old,target_is_directory=True)
 # Execute the exact patched shared analyzer that preparation will freeze.
 source=(template/'analyze.py').read_text().replace("int(o[k]) for k in ['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','accepted']", "int(o[k]) for k in ['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','accepted','range_rejected']")
 source=source.replace("['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected']", "['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','range_rejected']")
 (root/'analyze.py').write_text(source);shutil.copy2(template/'metrics.py',root/'metrics.py');shutil.copy2(here/'compare.py',root/'compare.py')
 subprocess.run(['python3',str(root/'analyze.py'),str(new)],check=True)
 subprocess.run(['python3',str(root/'compare.py'),str(new)],check=True)
 report=json.loads((new/'derived/range-comparison/report.json').read_text())
 assert report['status']=='CAUSAL_COMPARISON_VALID_REVIEW_EFFECT'
 assert report['first_call_range_excluded']==1 and report['prefix_observations_exactly_equal']
 # A changed pre-target state must invalidate causal attribution.
 with (new/'diagnostics/frames.csv').open() as f:rr=list(csv.DictReader(f));names=list(rr[0])
 rr[0]['post_px']='999'
 with (new/'diagnostics/frames.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=names);w.writeheader();w.writerows(rr)
 (new/'derived/range-comparison').rename(new/'derived/range-comparison-valid-fixture')
 subprocess.run(['python3',str(root/'compare.py'),str(new)],check=True)
 bad=json.loads((new/'derived/range-comparison/report.json').read_text());assert bad['status']=='HISTORY_OR_INPUT_MISMATCH_DO_NOT_ATTRIBUTE_EFFECT'
 print('PASS: actual C++ logger -> shared analysis -> causal comparison; injected history mismatch detected. Synthetic fixtures only.')
