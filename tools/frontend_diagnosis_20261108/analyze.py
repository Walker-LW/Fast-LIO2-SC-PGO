"""Validate new logs and compare with existing baseline. Never calculate GT accuracy."""
from pathlib import Path
import csv,json,sys
from decimal import Decimal
from collections import defaultdict
import numpy as np
import rosbag
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from metrics import matrix,spectrum,rotation

def rows(p):
 with p.open() as f:return list(csv.DictReader(f))

def main():
 r=Path(sys.argv[1]);out=r/'derived/diagnosis';out.mkdir(exist_ok=False)
 assert not list((r/'raw').glob('*.active')),'Close recorders first'
 frames=rows(r/'diagnostics/frames.csv');obs=rows(r/'diagnostics/observations.csv')
 assert frames and obs,'Missing diagnostics'
 by=defaultdict(list)
 for o in obs:
  assert sum(int(o[k]) for k in ['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','accepted'])==int(o['downsampled'])
  assert int(o['valid'])==int(int(o['accepted'])>0)
  if not int(o['rematch']):assert not int(o['neighbor_short']) and not int(o['neighbor_far'])
  by[o['scan_id']].append(o)
 previous=0
 derived=[];all_sensitivity=[]
 for f in frames:
  assert int(f['scan_id'])==previous+1;previous+=1
  os=by[f['scan_id']];assert len(os)==int(f['observation_calls'])
  assert [int(o['call']) for o in os]==list(range(1,len(os)+1))
  good=[o for o in os if int(o['valid'])]
  for o in good:
   G=matrix(o);sp=spectrum(G,int(o['accepted']))
   assert np.isfinite(G).all() and not sp['negative_S_exceeds_roundoff']
   # Unit fitted normals imply trace(Gtt)*R == accepted count.
   assert abs(np.trace(G[:3,:3])*float(o['R'])/int(o['accepted'])-1)<1e-4
  d={'scan_id':f['scan_id'],'relative_s':float(f['relative_s']),'status':f['status'],'preprocessed':int(f['preprocessed']),'deskewed':int(f['deskewed']),'downsampled':int(f['downsampled']),'accepted':int(os[-1]['accepted']) if os else 0,'calls':len(os),'valid_calls':len(good),'all_calls_invalid':int(bool(os) and not good)}
  for key in ['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected']:
   d[key+'_ratio']=int(os[-1][key])/max(int(f['downsampled']),1) if os else float('nan')
  pred=np.array([float(f['pred_p'+k]) for k in 'xyz']);post=np.array([float(f['post_p'+k]) for k in 'xyz']);dp=post-pred
  d['update_m']=float(np.linalg.norm(dp));d['update_ms']=float(f['update_ms'])
  d['update_rotation_deg']=float(np.degrees(np.arccos(np.clip((np.trace(rotation([f['pred_q'+k] for k in 'xyzw']).T@rotation([f['post_q'+k] for k in 'xyzw']))-1)/2,-1,1))))
  for key in ['S0_per_point','S1_per_point','S2_per_point','T0_per_point','T1_per_point','T2_per_point','ux','uy','uz','weak_update_m','weak_P_pred','weak_P_post','min_eigen_gap_relative']:d[key]=float('nan')
  if good:
   # Use first valid call to compare weakness BEFORE later iteration motion.
   o=good[0];G=matrix(o);sp=spectrum(G,int(o['accepted']));u=sp['u']
   for i in range(3):d['S%d_per_point'%i]=float(sp['normalized_S'][i]);d['T%d_per_point'%i]=float(sp['normalized_T'][i]);d['u'+'xyz'[i]]=float(u[i])
   d['weak_update_m']=float(abs(u@dp));d['min_eigen_gap_relative']=sp['min_eigen_gap_relative']
   for prefix in ['pred','post']:
    C=np.array([[float(f[prefix+'_P%d%d'%(i,j)]) for j in range(3)] for i in range(3)])
    d['weak_P_'+prefix]=float(u@C@u)
   for tol in [1e-6,1e-8,1e-10]:
    s=spectrum(G,int(o['accepted']),tol)
    all_sensitivity.append({'scan_id':f['scan_id'],'relative_s':d['relative_s'],'rtol':tol,'rotation_rank':s['rotation_rank'],'min_S_per_point':float(s['normalized_S'][0])})
  derived.append(d)
 for name,data in [('frame-metrics.csv',derived),('schur-sensitivity.csv',all_sensitivity)]:
  with (out/name).open('x',newline='') as f:w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
 # Compare real recorded outputs with the full prior baseline, exact integer timestamps.
 def tum(p):
  result={}
  for l in p.read_text().splitlines():
   c=l.split();ns=int(Decimal(c[0])*1000000000);assert ns not in result;result[ns]=np.array(list(map(float,c[1:])))
  return result
 old=tum(Path('/baseline/derived/trajectory.tum'));new=tum(r/'derived/trajectory.tum')
 shared=sorted(set(old)&set(new));assert shared,'No comparable outputs'
 delta=np.array([np.linalg.norm(new[t][:3]-old[t][:3]) for t in shared]);angle=[]
 for t in shared:angle.append(np.degrees(np.arccos(np.clip((np.trace(rotation(old[t][3:]).T@rotation(new[t][3:]))-1)/2,-1,1))))
 updated=[f for f in frames if f['status']=='updated'];assert len(updated)==len(new),'Diagnostics vs Odometry row count differs'
 meta=json.loads((r/'config/input.json').read_text());tail=meta['selected']['/livox/avia/lidar']['last_header_ns']
 assert abs(int(frames[-1]['end_ns'])-max(old))<1000000,'Did not reach baseline output tail'
 for f in updated:
  stamp=int(f['end_ns']);candidates=[t for t in [stamp+i for i in range(-512,513)] if t in new]
  assert len(candidates)==1,('Frame/Odometry time association',stamp)
  t=candidates[0];assert np.max(np.abs(new[t][:3]-np.array([float(f['post_p'+k]) for k in 'xyz'])))<1e-12
 report={'status':'LOG_STRUCTURE_VALID_OUTPUT_COMPARISON_REQUIRES_REVIEW','frames':len(frames),'observation_calls':len(obs),'updated_scans':len(updated),'invalid_observation_calls':sum(not int(o['valid']) for o in obs),'all_invalid_scans':sum(d['all_calls_invalid'] for d in derived),'baseline_pose_count':len(old),'diagnostic_pose_count':len(new),'common_exact_timestamps':len(shared),'missing_baseline_timestamps':len(set(old)-set(new)),'extra_diagnostic_timestamps':len(set(new)-set(old)),'last_frame_begin_minus_last_input_header_s':(int(frames[-1]['begin_ns'])-tail)/1e9,'last_output_minus_baseline_last_output_s':(max(new)-max(old))/1e9,'position_difference_m':{'max':float(delta.max()),'p95':float(np.percentile(delta,95))},'rotation_difference_deg':{'max':float(max(angle))},'all_numeric_pose_components_exactly_equal':all(np.array_equal(old[t],new[t]) for t in shared),'limits':['Not GT accuracy or proof of correct matches','Weak direction is from first VALID call, not necessarily final linearization','Near-repeated eigenvalues require weak-subspace interpretation; no physical degeneracy threshold chosen','Model covariance is not independent true error'],'top_update_candidates':sorted([d for d in derived if np.isfinite(d['update_m'])],key=lambda d:d['update_m'],reverse=True)[:10]}
 # Full and focused aligned timelines.
 for tag,window in [('full',None),('focus',(152,157))]:
  data=[d for d in derived if window is None or window[0]<=d['relative_s']<=window[1]]
  t=[d['relative_s'] for d in data];fig,ax=plt.subplots(5,1,figsize=(13,13),sharex=True,constrained_layout=True)
  for key in ['downsampled','accepted']:ax[0].plot(t,[d[key] for d in data],label=key)
  for key in ['T0_per_point','S0_per_point','S1_per_point','S2_per_point']:ax[1].plot(t,[d[key] for d in data],label=key)
  for key in ['update_m','weak_update_m']:ax[2].plot(t,[d[key] for d in data],label=key)
  for key in ['weak_P_pred','weak_P_post']:ax[3].plot(t,[d[key] for d in data],label=key)
  for key in ['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected']:ax[4].plot(t,[d[key+'_ratio'] for d in data],label=key)
  for a in ax:a.legend();a.grid(alpha=.3)
  ax[0].set_ylabel('points');ax[1].set_ylabel('information / point');ax[2].set_ylabel('m');ax[3].set_ylabel('model variance m^2');ax[4].set_ylabel('rejected / downsampled');ax[4].set_xlabel('seconds from first processed scan')
  fig.suptitle('Recorded geometry and update diagnostics; no GT degeneracy labels');fig.savefig(out/(tag+'-timeline.png'),dpi=140);plt.close(fig)
 # Same-time trajectory preview without alignment.
 fig,ax=plt.subplots(1,2,figsize=(13,6),constrained_layout=True)
 for a,data,title in [(ax[0],old,'Existing blind=1 baseline'),(ax[1],new,'Record-only diagnostic frontend')]:
  xyz=np.array([data[t][:3] for t in shared]);a.plot(xyz[:,0],xyz[:,1]);a.scatter(*xyz[0,:2],c='red');a.set_title(title);a.set_aspect('equal');a.grid(alpha=.3)
 xyz=np.array([data[t][:3] for data in [old,new] for t in shared]);lims=[xyz.min(axis=0),xyz.max(axis=0)]
 for a in ax:a.set_xlim(lims[0][0]-1,lims[1][0]+1);a.set_ylim(lims[0][1]-1,lims[1][1]+1)
 fig.savefig(out/'trajectory-before-after.png',dpi=140);plt.close(fig)
 # Matching scan stamps and point indices on both sides; check counts, retain differences.
 def clouds(paths):
  k=0
  for p in paths:
   with rosbag.Bag(str(p)) as bag:
    for _,m,_ in bag.read_messages(topics=['/cloud_registered']):
     if m.header.stamp.to_nsec() in shared:
      if k%5==0:
       fields={f.name:f for f in m.fields};dt=np.dtype({'names':['x','y','z'],'formats':['<f4']*3,'offsets':[fields[v].offset for v in ['x','y','z']],'itemsize':m.point_step})
       a=np.frombuffer(m.data,dt).reshape(-1);yield m.header.stamp.to_nsec(),np.column_stack([a[v] for v in ['x','y','z']])[::10],m.width*m.height
      k+=1
 oldcloud=dict((t,(p,n)) for t,p,n in clouds(sorted(Path('/baseline/raw').glob('cloud*.bag'))))
 left=[];right=[];same_counts=True;paired=0
 for t,p,n in clouds(sorted((r/'raw').glob('cloud*.bag'))):
  if t not in oldcloud:continue
  q,qn=oldcloud[t];same_counts &= n==qn
  if n!=qn:continue
  left.append(q);right.append(p);paired+=1
 if left:
  fig,ax=plt.subplots(1,2,figsize=(14,7),constrained_layout=True);allpoints=[]
  for a,blocks,title in [(ax[0],left,'Baseline scans'),(ax[1],right,'Diagnostic scans')]:
   pts=np.concatenate(blocks);allpoints.append(pts);a.scatter(pts[:,0],pts[:,1],s=.1);a.set_title(title);a.set_aspect('equal')
  pts=np.concatenate(allpoints);lo=np.percentile(pts[:,:2],.1,axis=0);hi=np.percentile(pts[:,:2],99.9,axis=0)
  for a in ax:a.set_xlim(lo[0]-1,hi[0]+1);a.set_ylim(lo[1]-1,hi[1]+1)
  fig.suptitle('Same common scan timestamps and point indices; common frame; no alignment. Display percentile crop only.')
  fig.savefig(out/'map-before-after.png',dpi=160);plt.close(fig)
 report['map_preview']={'paired_scans':paired,'equal_point_counts':same_counts,'scan_stride':5,'point_stride':10,'note':'Recorded native points at common stamps/indices; not an independent proof of identical deskewed local inputs'}
 # Plot a real detailed frame with a large update; no extra online point exports.
 detailfile=r/'diagnostics/correspondences.csv'
 with detailfile.open() as f:
  available={v['scan_id'] for v in csv.DictReader(f)}
 candidates=[d for d in derived if d['scan_id'] in available and np.isfinite(d['update_m'])]
 if candidates:
  chosen=max(candidates,key=lambda d:d['update_m']);sid=chosen['scan_id'];entries=[]
  with detailfile.open() as f:
   for v in csv.DictReader(f):
    if v['scan_id']==sid and v['neighbor_index'] in ['0','-1']:entries.append(v)
  calls=sorted(set(int(v['call']) for v in entries));fig,ax=plt.subplots(1,2,figsize=(14,6),constrained_layout=True)
  for a,c in zip(ax,[calls[0],calls[-1]]):
   block=[v for v in entries if int(v['call'])==c];pts=np.array([[float(v[k]) for k in ['wx','wy','wz']] for v in block]);code=np.array([int(v['reason']) for v in block]);a.scatter(pts[:,0],pts[:,1],c=code,vmin=1,vmax=6,cmap='tab10',s=4)
   accepted=[v for v in block if v['reason']=='6'];a.set_title('Scan %s, call %d: reason codes 1..6'%(sid,c));a.set_aspect('equal')
   for v in accepted[::max(1,len(accepted)//40)]:
    a.arrow(float(v['wx']),float(v['wy']),float(v['nx']),float(v['ny']),width=.01,color='gray',alpha=.6)
   o=next(v for v in by[sid] if int(v['call'])==c)
   if int(o['accepted']):
    u=spectrum(matrix(o),int(o['accepted']))['u'];a.arrow(float(o['px']),float(o['py']),u[0]*3,u[1]*3,width=.04,color='red')
  fig.suptitle('World XY: actual scan points, accepted normals and candidate weak direction (red); inspect 3D CSV for full geometry')
  fig.savefig(out/'local-correspondences.png',dpi=150);plt.close(fig)
  report['local_geometry_scan_id']=sid
 (out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=True)+'\n')
 print(json.dumps({k:v for k,v in report.items() if k!='top_update_candidates'},indent=2))

if __name__=='__main__':main()
