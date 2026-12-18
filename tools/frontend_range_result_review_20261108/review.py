"""Read-only audit of a failed causal comparison and extended keep-alive tail."""
from pathlib import Path
from collections import defaultdict
import csv,json,hashlib,shutil,sys,re
from itertools import zip_longest
from decimal import Decimal
import numpy as np
import rosbag
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
r=Path('/run-experiment');ref=Path('/reference');out=Path('/out')
def rows(p):
 with p.open() as f:return list(csv.DictReader(f))
def numeric(x):
 try:return float(x)
 except ValueError:return x
def different(a,b,exclude=()):return [k for k in a if k not in exclude and a[k]!=b[k] and not (a[k].lower()=='nan' and b[k].lower()=='nan')]
fa=rows(ref/'diagnostics/frames.csv');fb=rows(r/'diagnostics/frames.csv');oa=rows(ref/'diagnostics/observations.csv');ob=rows(r/'diagnostics/observations.csv')
A={f['scan_id']:f for f in fa};B={f['scan_id']:f for f in fb};aa={(o['scan_id'],o['call']):o for o in oa}
firstframe=None;firstobs=None;prefixframes=0
for a,b in zip(fa,fb):
 dd=different(a,b,['update_ms'])
 if dd and firstframe is None:firstframe={'scan_id':b['scan_id'],'relative_s':float(b['relative_s']),'columns':dd,'differences':{k:[a[k],b[k]] for k in dd}}
 if firstframe is None:prefixframes+=1
for o in ob:
 a=aa.get((o['scan_id'],o['call']))
 dd=different(a,o) if a else ['new_call']
 if dd:
  firstobs={'scan_id':o['scan_id'],'call':o['call'],'relative_s':float(o['relative_s']),'rematch':int(o['rematch']),'changed_columns':dd,'same_entry_pose':all(o[k]==a[k] for k in ['px','py','pz','qx','qy','qz','qw']),'same_rejection_and_acceptance_counts':all(o[k]==a[k] for k in ['downsampled','neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','accepted']),'first_two_calls_exact':all(not different(aa[(o['scan_id'],str(j))],next(v for v in ob if v['scan_id']==o['scan_id'] and v['call']==str(j))) for j in [1,2])};break
def xyz(m):
 fs={f.name:f for f in m.fields};dt=np.dtype({'names':['x','y','z','intensity'],'formats':['<f4']*4,'offsets':[fs[k].offset for k in ['x','y','z','intensity']],'itemsize':m.point_step});a=np.frombuffer(m.data,dt);return np.column_stack([a[k] for k in ['x','y','z','intensity']])
sid=firstobs['scan_id'];divtime=int(B[sid]['end_ns']);targettime=int(B['1543']['end_ns'])
def selected_body(folder):
 found={}
 for p in sorted(folder.glob('cloud*.bag')):
  with rosbag.Bag(str(p)) as bag:
   for _,m,_ in bag.read_messages(topics=['/cloud_registered_body']):
    ns=m.header.stamp.to_nsec()
    for label,t in [('first_divergent_frame',divtime),('target',targettime)]:
     if abs(ns-t)<512:found[label]=(ns,xyz(m))
 return found
body_a=selected_body(ref/'raw');body_b=selected_body(r/'raw');firstobs['same_deskewed_body_XYZI']=np.array_equal(body_a['first_divergent_frame'][1],body_b['first_divergent_frame'][1])

def pcd(p):
 with p.open('rb') as f:
  hdr={}
  while True:
   line=f.readline().decode().strip()
   if line and not line.startswith('#'):v=line.split();hdr[v[0]]=v[1:]
   if line.startswith('DATA '):break
  offset=f.tell()
 assert set(hdr['SIZE'])=={'4'} and set(hdr['TYPE'])=={'F'} and set(hdr['COUNT'])=={'1'}
 dt=np.dtype([(v,'<f4') for v in hdr['FIELDS']]);N=int(hdr['POINTS'][0]);assert offset+N*dt.itemsize==p.stat().st_size
 return np.memmap(str(p),dtype=dt,mode='r',offset=offset,shape=(N,))
native=pcd(r/'PCD/scans.pcd');total=0;cloudn=0;match=True;finite=True;last_receipt=0;world_stamps=[];body_stamps=[]
for p in sorted((r/'raw').glob('cloud*.bag')):
 with rosbag.Bag(str(p)) as bag:
  for topic,m,t in bag.read_messages(topics=['/cloud_registered','/cloud_registered_body']):
   if topic=='/cloud_registered_body':body_stamps.append(m.header.stamp.to_nsec());continue
   a=xyz(m);b=np.column_stack([native[k][total:total+len(a)] for k in ['x','y','z','intensity']]);assert len(a)==len(b)
   match &= np.array_equal(a,b);finite &= bool(np.isfinite(a).all());total+=len(a);cloudn+=1;last_receipt=max(last_receipt,t.to_nsec());world_stamps.append(m.header.stamp.to_nsec())
assert total==len(native)
pose=[];receipt=[];clock=[];topic_counts={}
with rosbag.Bag(str(r/'raw/odometry.bag')) as bag:
 topic_counts={k:v.message_count for k,v in bag.get_type_and_topic_info().topics.items()}
 for topic,m,t in bag.read_messages(topics=['/Odometry','/clock']):
  if topic=='/clock':clock.append((t.to_nsec(),m.clock.to_nsec()))
  else:pose.append(m.header.stamp.to_nsec());receipt.append(t.to_nsec())
assert pose==world_stamps==body_stamps
lateclock=[c for c in clock if c[0]>max(receipt)]
lategeom=sum(t>max(receipt)+1000000000 for t in [last_receipt])
# Quantify divergence evolution on matching scan IDs/time stamps.
ts=[];deltas=[];angles=[]
def rot(q):
 x,y,z,w=np.array(q)/np.linalg.norm(q)
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
for f in fb:
 a=A[f['scan_id']];ts.append(float(f['relative_s']));deltas.append(float(np.linalg.norm([float(f['post_p'+k])-float(a['post_p'+k]) for k in 'xyz'])));q=[float(f['post_q'+k]) for k in 'xyzw'];qa=[float(a['post_q'+k]) for k in 'xyzw'];angles.append(0. if q==qa else float(np.degrees(np.arccos(np.clip((np.trace(rot(q).T@rot(qa))-1)/2,-1,1)))))
thresholds={str(v):next(({'scan_id':fb[i]['scan_id'],'relative_s':ts[i],'difference_m':d} for i,d in enumerate(deltas) if d>v),None) for v in [.001,.01,.1,1,10,100]}
pre=[deltas[i] for i,f in enumerate(fb) if int(f['begin_ns'])<int(B['1543']['begin_ns'])]
target=B['1543'];ta=A['1543'];pred_delta=float(np.linalg.norm([float(target['pred_p'+k])-float(ta['pred_p'+k]) for k in 'xyz']))
range_scans=sorted({o['scan_id'] for o in ob if int(o['range_rejected'])})
logs=list((r/'ros_logs').rglob('roslaunch-*.log'));shutdown=[]
for p in logs:
 for line in p.read_text().splitlines():
  if any(k in line for k in ['sending SIGINT','SIGINT killed','SIGTERM killed','escalating','process has finished']):shutdown.append(line)
report={'scope':'Read-only audit; no repeat playback or estimator run','first_divergent_frame':firstframe,'identical_frame_prefix_count':prefixframes,'first_divergent_observation':firstobs,'pre_target_max_position_difference_m':max(pre),'target_prior_position_difference_m':pred_delta,'range_nonzero_scan_ids':range_scans,'target_original_vs_new_downsampled':[int(ta['downsampled']),int(target['downsampled'])],'divergence_thresholds':thresholds,'maximum_position_difference_m':max(deltas),'terminal_position_difference_m':deltas[-1],'integrity':{'active_bags':list(map(str,(r/'raw').glob('*.active'))),'diagnostic_frames':len(fb),'observations':len(ob),'odometry_count':len(pose),'world_cloud_count':cloudn,'body_cloud_count':len(body_stamps),'native_pcd_points':len(native),'native_pcd_size':(r/'PCD/scans.pcd').stat().st_size,'native_header_payload_valid':True,'native_XYZI_finite':finite,'native_XYZI_exactly_equal_all_recorded_world_scans':match,'all_odom_world_body_header_sequences_equal':True,'last_output_header_ns':pose[-1]},'late_stop':{'user_duration_s':735.304126,'selected_topic_duration_s':403.739887,'display_extra_duration_s':735.304126-403.739887,'clock_messages_after_last_odometry_receipt':len(lateclock),'last_recorded_clock_minus_last_odometry_header_s':(clock[-1][1]-pose[-1])/1e9,'odometry_messages_after_last_output_header':0,'last_world_receipt_minus_last_odometry_receipt_s':(last_receipt-max(receipt))/1e9,'note':'Full odometry/world/body counts and header sequences match expected extent; keep-alive clock continues, no extra odometry or repeated scan sequence was recorded. This does not prove every original input was internally consumed.'},'shutdown_log_evidence':shutdown,'causal_status':'INVALID_PRE_TARGET_GEOMETRY_DIVERGENCE','interpretation':'Range activates only on scan1543; first difference already occurs at scan1391 rematching with identical entry pose, preceding calls and deskewed scan. Exact nearest supports/map snapshot were not recorded at1391, so the internal cause of different matching geometry remains unresolved.','limits':['The hundreds-of-meters change is not GT error and cannot be attributed to the 50m intervention.','Pre-target observation geometry differs across two different binaries. Added implementation or compilation effects have not been excluded; same-binary run-to-run nondeterminism is not established. Async rebuild, neighbor ordering and numerical effects remain hypotheses.']}
(out/'audit.json').write_text(json.dumps(report,indent=2)+'\n')
with (out/'trajectory-differences.csv').open('w',newline='') as f:w=csv.writer(f);w.writerow(['scan_id','relative_s','position_difference_m','rotation_difference_deg']);w.writerows((v['scan_id'],t,d,a) for v,t,d,a in zip(fb,ts,deltas,angles))
fig,ax=plt.subplots(2,1,figsize=(12,8),constrained_layout=True)
ax[0].plot(ts,deltas);ax[0].set_ylabel('difference to reference (m)');ax[0].set_xlabel('seconds from first diagnostic scan')
sel=[i for i,t in enumerate(ts) if 138.5<=t<=155];ax[1].semilogy([ts[i] for i in sel],[max(deltas[i],1e-8) for i in sel]);ax[1].set_ylabel('difference (m), log scale');ax[1].set_xlabel('diagnostic seconds; floor 1e-8 for display')
for a in ax:a.axvline(float(B['1543']['relative_s']),c='r',ls=':',label='50m intervention');a.axvline(float(B['1391']['relative_s']),c='orange',ls='--',label='first matching divergence');a.grid(alpha=.3);a.legend()
fig.suptitle('Divergence begins BEFORE range intervention; not an accuracy comparison');fig.savefig(out/'divergence-before-intervention.png',dpi=150);plt.close(fig)
for folder,names in [('range-comparison',['target-comparison.png']),('diagnosis',['map-before-after.png','full-timeline.png'])]:
 for name in names:shutil.copy2(r/'derived'/folder/name,out/name)
print(json.dumps(report,indent=2))
