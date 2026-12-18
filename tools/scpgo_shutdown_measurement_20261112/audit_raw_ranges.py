"""Read selected original messages only; no ROS playback or new ICP."""
from pathlib import Path
import json,numpy as np,rosbag,rospy,hashlib
R=Path('/original');O=Path('/out')
events=[json.loads(s) for s in (R/'diagnostics/backend.jsonl').read_text().splitlines()]
key={r['index']:r['time_s'] for r in events if r['event']=='keyframe'}
front=[json.loads(s) for s in (R/'diagnostics/frontend.jsonl').read_text().splitlines()]
ready=[r for r in front if r['event']=='scan_ready']
ids=sorted({r['current'] for r in events if r['event']=='icp' and r['current']>=270});assert len(ids)==10
selected={}
for i in ids:
 r=min(ready,key=lambda r:abs(r['end_ns']/1e9-key[i]));assert abs(r['end_ns']/1e9-key[i])<1e-6
 selected[r['begin_ns']]=(i,r)
reports=[]
with rosbag.Bag('/datasets/Corridor02.bag') as bag:
 for _,m,_ in bag.read_messages(topics=['/livox/avia/lidar'],start_time=rospy.Time.from_sec(min(selected)/1e9-1),end_time=rospy.Time.from_sec(max(selected)/1e9+1)):
  t=m.header.stamp.to_nsec()
  if t not in selected:continue
  i,scan=selected[t]
  xyz=np.array([(p.x,p.y,p.z) for p in m.points],float);ranges=np.linalg.norm(xyz,axis=1)
  valid=np.array([(p.line<6 and (p.tag&0x30) in [0,0x10]) for p in m.points]);valid[0]=False
  chosen=valid&(np.cumsum(valid)%3==0)&(ranges>1)
  reports.append(dict(keyframe=i,lidar_header_ns=t,input_points=len(xyz),all_input_range_max_m=float(ranges.max()),line_tag_blind_every3_selected_points=int(chosen.sum()),selected_over100m=int(np.sum(chosen&(ranges>100))),selected_range_max_m=float(ranges[chosen].max()),scan_ready_points=scan['points'],note='Preprocess duplicate-point predicate not replayed; raw selected ranges only.'))
assert len(reports)==10,len(reports)
(O/'raw-range-audit.json').write_text(json.dumps(sorted(reports,key=lambda r:r['keyframe']),indent=2))
print(json.dumps(reports,indent=2))
