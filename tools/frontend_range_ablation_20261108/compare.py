"""Causal checks against the existing record-only run; no GT accuracy claim."""
from pathlib import Path
from collections import defaultdict
from decimal import Decimal
import csv,json,sys
import numpy as np
import rosbag
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from metrics import matrix,spectrum,rotation
def rows(p):
 with p.open() as f:return list(csv.DictReader(f))
def tum(p):
 d={}
 for line in p.read_text().splitlines():
  c=line.split();t=int(Decimal(c[0])*10**9);assert t not in d;d[t]=np.array(list(map(float,c[1:])))
 return d
def summarize_calls(fs,os):
 states=[np.array([float(o[k]) for k in ['px','py','pz']]) for o in os]+[np.array([float(fs['post_p'+k]) for k in 'xyz'])]
 return [{'call':int(o['call']),'rematch':int(o['rematch']),'accepted':int(o['accepted']),'range_rejected':int(o.get('range_rejected',0)), 'next_position_step_m':float(np.linalg.norm(states[i+1]-states[i])),'next_position_step_xyz_m':(states[i+1]-states[i]).tolist(),'fit_abs_p50':float(o['fit_abs_p50']),'accepted_abs_p95':float(o['accepted_abs_p95'])} for i,o in enumerate(os)]
def main():
 r=Path(sys.argv[1]);old=Path('/reference');out=r/'derived/range-comparison';out.mkdir(exist_ok=False)
 f=rows(r/'diagnostics/frames.csv');a=rows(old/'diagnostics/frames.csv');o=rows(r/'diagnostics/observations.csv');b=rows(old/'diagnostics/observations.csv')
 manifest=json.loads((r/'config/manifest.json').read_text());target=str(manifest['target_scan_id']);targetns=manifest['target_begin_ns']
 fm={x['scan_id']:x for x in f};am={x['scan_id']:x for x in a};new=defaultdict(list);ref=defaultdict(list)
 for v in o:
  assert sum(int(v[k]) for k in ['neighbor_short','neighbor_far','cached_rejected','plane_failed','residual_rejected','accepted','range_rejected'])==int(v['downsampled'])
  if abs(int(v['begin_ns'])-targetns)>1000:assert int(v['range_rejected'])==0,'Range exclusion outside target'
  new[v['scan_id']].append(v)
 for v in b:ref[v['scan_id']].append(v)
 assert target in fm and target in am
 prefix=[v for v in f if int(v['begin_ns'])<targetns-1000]
 expected=[v for v in a if int(v['begin_ns'])<targetns-1000]
 prefix_equal=len(prefix)==len(expected)
 # Ignore wall-clock timing; compare ALL numerical recorded state/count fields.
 for x,y in zip(prefix,expected):
  prefix_equal &= all(x[k]==y[k] or (np.isnan(float(x[k])) and np.isnan(float(y[k]))) for k in x if k not in ['status','update_ms']) and x['status']==y['status']
 prior_equal=all(fm[target][k]==am[target][k] for k in fm[target] if k.startswith('pred_'))
 target_f= fm[target];target_a=am[target]
 dsame=all(target_f[k]==target_a[k] for k in ['begin_ns','end_ns','preprocessed','deskewed','downsampled'])
 first_mask=int(new[target][0]['range_rejected']);assert first_mask>0,'Target range policy did not exclude points'
 # Independently verify the actual point mask in each recorded target callback.
 point_counts=defaultdict(lambda:defaultdict(int))
 with (r/'diagnostics/correspondences.csv').open() as stream:
  for v in csv.DictReader(stream):
   if v['scan_id']!=target or v['neighbor_index'] not in ['0','-1']:continue
   distance=np.linalg.norm([float(v[k]) for k in ['bx','by','bz']]);code=int(v['reason'])
   if distance>50:assert code==7,('Far point not masked',v['index'])
   if code==7:assert distance>50,('Near point incorrectly masked',v['index'])
   point_counts[v['call']][code]+=1
 for v in new[target]:assert point_counts[v['call']][7]==int(v['range_rejected'])
 # The first candidate geometry before applying policy must match the prior run.
 def target_cloud(folder):
  target_end=int(fm[target]['end_ns'])
  for p in sorted(folder.glob('cloud*.bag')):
   with rosbag.Bag(str(p)) as bag:
    for _,m,_ in bag.read_messages(topics=['/cloud_registered_body']):
     if abs(m.header.stamp.to_nsec()-target_end)<=512:
      fields={x.name:x for x in m.fields};dt=np.dtype({'names':['x','y','z','intensity'],'formats':['<f4']*4,'offsets':[fields[k].offset for k in ['x','y','z','intensity']],'itemsize':m.point_step});data=np.frombuffer(m.data,dt);return np.column_stack([data[k] for k in ['x','y','z','intensity']])
  raise RuntimeError('Target body cloud missing')
 body_equal=np.array_equal(target_cloud(r/'raw'),target_cloud(old/'raw'))
 A=tum(old/'derived/trajectory.tum');B=tum(r/'derived/trajectory.tum');common=sorted(set(A)&set(B))
 def delta(x):return np.array([float(x['post_p'+k])-float(x['pred_p'+k]) for k in 'xyz'])
 ad=delta(target_a);bd=delta(target_f)
 acalls=summarize_calls(target_a,ref[target]);bcalls=summarize_calls(target_f,new[target]);prefix_obs_equal=True
 for v in prefix:
  sid=v['scan_id'];xx=new[sid];yy=ref[sid];prefix_obs_equal &= len(xx)==len(yy)
  for x,y in zip(xx,yy):prefix_obs_equal &= all(x[k]==y[k] for k in y)
 report={'status':'CAUSAL_COMPARISON_VALID_REVIEW_EFFECT' if prefix_equal and prefix_obs_equal and prior_equal and dsame and body_equal else 'HISTORY_OR_INPUT_MISMATCH_DO_NOT_ATTRIBUTE_EFFECT','parameter':'observation/max_range_m','max_range_m':50.,'scope':'one target scan only','target_scan_id':target,'target_begin_ns':targetns,'prefix_frame_count':len(prefix),'prefix_recorded_states_and_counts_exactly_equal':prefix_equal,'prefix_observations_exactly_equal':prefix_obs_equal,'target_prediction_exactly_equal':prior_equal,'target_scan_time_and_point_counts_equal':dsame,'target_deskewed_body_XYZI_exactly_equal':body_equal,'target_range_mask_verified_from_actual_point_coordinates':True,'first_call_range_excluded':first_mask,'baseline_update_m':float(np.linalg.norm(ad)),'range_update_m':float(np.linalg.norm(bd)),'baseline_update_xyz_m':ad.tolist(),'range_update_xyz_m':bd.tolist(),'baseline_calls':acalls,'range_calls':bcalls,'baseline_last_step_position_bound_met':max(abs(v) for v in acalls[-1]['next_position_step_xyz_m'])<=.001,'range_last_step_position_bound_met':max(abs(v) for v in bcalls[-1]['next_position_step_xyz_m'])<=.001,'common_output_timestamps':len(common),'maximum_position_change_to_reference_m':float(max(np.linalg.norm(A[t][:3]-B[t][:3]) for t in common)),'terminal_position_change_to_reference_m':float(np.linalg.norm(A[common[-1]][:3]-B[common[-1]][:3])),'limits':['Position bound alone is not full-state convergence','Smaller update/residual is not accuracy improvement','The map update algorithm and full cloud publication are unchanged; positions and later map contents can change after the target','Not a full-sequence maximum-range filtering evaluation']}
 for label,bycall in [('baseline',ref[target]),('range',new[target])]:
  first=next((v for v in bycall if int(v['valid'])),None)
  if first:sp=spectrum(matrix(first),int(first['accepted']));report[label+'_first_call_S_eigenvalues']=sp['S'].tolist()
 (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
 window=[sid for sid in fm if 152<=float(fm[sid]['relative_s'])<=157 and sid in am]
 fig,ax=plt.subplots(3,1,figsize=(12,9),sharex=True,constrained_layout=True);times=[float(fm[s]['relative_s']) for s in window]
 for label,fs,os in [('baseline',am,ref),('range50',fm,new)]:
  ax[0].plot(times,[np.linalg.norm(delta(fs[s])) for s in window],label=label)
  ax[1].plot(times,[int(os[s][-1]['accepted']) if os[s] else 0 for s in window],label=label)
  ax[2].plot(times,[summarize_calls(fs[s],os[s])[-1]['next_position_step_m'] if os[s] else np.nan for s in window],label=label)
 for aa in ax:aa.legend();aa.grid(alpha=.3);aa.axvline(float(target_f['relative_s']),ls=':',c='r')
 ax[0].set_ylabel('net correction m');ax[1].set_ylabel('accepted points');ax[2].set_ylabel('last iterate step m');ax[2].set_xlabel('seconds from first diagnostic scan')
 fig.suptitle('Single-scan observation range intervention; changes are not GT errors');fig.savefig(out/'target-comparison.png',dpi=150);plt.close(fig)
 print(json.dumps(report,indent=2))
if __name__=='__main__':main()
