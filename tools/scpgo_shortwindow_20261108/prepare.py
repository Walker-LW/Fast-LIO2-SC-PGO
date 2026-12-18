"""Freeze inputs and extract original frontend messages; never run SLAM."""
from pathlib import Path
import json, hashlib
import numpy as np
import rosbag
from sensor_msgs import point_cloud2

OUT=Path('/out'); OLD=Path('/previous'); RUN=Path('/run')
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(2**20),b''): h.update(b)
    return h.hexdigest()
def write_pcd(p,a):
    a=np.asarray(a,dtype='<f4'); assert a.ndim==2 and a.shape[1]==4 and np.isfinite(a).all()
    with p.open('xb') as f:
        f.write(('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'%(len(a),len(a))).encode());f.write(a.tobytes())
def transform(a,T):
    b=a.copy();b[:,:3]=a[:,:3]@T[:3,:3].T+T[:3,3];return b
def quaternion_matrix(x,y,z,w):
    n=np.sqrt(x*x+y*y+z*z+w*w);x,y,z,w=np.array([x,y,z,w])/n
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                    [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                    [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def read_pcd(p):
    with p.open('rb') as f:
        header=[]
        while True:
            line=f.readline().decode().strip();header.append(line)
            if line.startswith('DATA '): break
        spec={x.split()[0]:x.split()[1:] for x in header if x and not x.startswith('#')}
        assert spec['DATA']==['binary']
        dtype=np.dtype([(n,'<f4',(int(c),)) if int(c)>1 else (n,'<f4') for n,c in zip(spec['FIELDS'],spec['COUNT'])])
        # PCL padding fields use SIZE/TYPE, all existing files here are float32.
        assert all(x=='4' for x in spec['SIZE']) and all(x=='F' for x in spec['TYPE'])
        a=np.frombuffer(f.read(),dtype=dtype);return np.column_stack([a[n] for n in ['x','y','z','intensity']])
def main():
    assert not (OUT/'manifest.json').exists(), 'Do not overwrite frozen experiment'
    pairs=json.loads((OLD/'manifest.json').read_text())['pairs'];assert len(pairs)==12
    files=list(sorted((RUN/'raw').glob('interfaces_*.bag')))+[RUN/'backend/times.txt',RUN/'backend/odom_poses.txt']
    files += [Path('/ws')/p for p in ['devel/lib/fast_lio/fastlio_mapping','devel_scpgo_geometry/lib/aloam_velodyne/alaserPGO','src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/fast_lio2/src/laserMapping.cpp','src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO/src/laserPosegraphOptimization.cpp','src/M3DGR/deployment-scpgo/runtime/corridor01-indoor.yaml']]
    files += [OLD/f'{p}-{c}-{kind}.pcd' for p,c in pairs for kind in ['source','target','raw-current']]
    inputs={str(p):sha(p) for p in files}
    spec={'date':'2026-11-08','authorization':'User authorized step 1: fixed frontend, terminal credible loop measurement case.',
      'status':'EXPLORATORY_PROTOCOL_FROZEN_BEFORE_NEW_RESULTS','pairs':pairs,'inputs_sha256':inputs,
      'treatment':'Current-side trailing 1.0 second submap versus same root single scan; both same PCL voxel processing.',
      'window':'Root and preceding even offsets 2,4,6,8,10 at ~10Hz, <=1.01s. Odd offsets held out; offsets11..15 disjoint past validation.',
      'fixed':{'voxel_m':.4,'correspondence_m':5.,'iterations':100,'transformation_epsilon':1e-6,'fitness_epsilon':1e-6,'ransac_iterations':0,'initial':'identity'},
      'controls':'Archived source/target at150 and5m reproduce earlier 48-run results. No production gate or factor changes.',
      'sensitivity':'Each rebuilt source variant: identity, +-0.5m each translation axis and +-5deg each rotation axis; no selection of best run.',
      'validation':'Fixed heldout sets, rematched directional cost profile, neighbor transform consistency. Short-window odom is used for aggregation, not truth.',
      'stopping':'12 fixed pairs, 2 source variants,13 initials,24 archived controls. No automatic window or threshold sweep.',
      'success':'Finite supported transform, improved heldout geometry and stable independent neighboring estimates; low residual alone insufficient. No calibrated hard truth threshold available.',
      'limits':['No independent metric relative pose truth','Correlated adjacent scans are not independent replicates','Historical submap and current aggregation inherit frontend errors','Sequence already used for development','Diagnostic normal/Hessian is conditional, not calibrated covariance'],
      'scripts_sha256':{p.name:sha(p) for p in OUT.glob('*') if p.suffix in ['.py','.cpp','.sh']}}
    (OUT/'protocol.json').write_text(json.dumps(spec,indent=2)+'\n')
    times=np.loadtxt(RUN/'backend/times.txt');assert len(times)==383
    odom={}; raw={}; header_count={'odom':0,'body':0}
    # Read all odometry; only retain body clouds near the predeclared current roots.
    for bagpath in sorted((RUN/'raw').glob('interfaces_*.bag')):
      with rosbag.Bag(str(bagpath)) as bag:
       for topic,msg,_ in bag.read_messages(topics=['/Odometry','/cloud_registered_body']):
        ns=msg.header.stamp.to_nsec();t=ns*1e-9
        if topic=='/Odometry':
          assert ns not in odom
          p=msg.pose.pose.position;q=msg.pose.pose.orientation;T=np.eye(4)
          T[:3,:3]=quaternion_matrix(q.x,q.y,q.z,q.w);T[:3,3]=[p.x,p.y,p.z]
          odom[ns]=T;header_count['odom']+=1
        else:
          header_count['body']+=1
          if any(-1.65<=t-times[c]<=.05 for _,c in pairs):
            assert ns not in raw
            a=np.asarray(list(point_cloud2.read_points(msg,field_names=('x','y','z','intensity'),skip_nans=False)),dtype=np.float32)
            assert np.isfinite(a).all();raw[ns]=a
    assert header_count=={'odom':4034,'body':4034},header_count
    stamps=np.array(sorted(odom),dtype=np.int64); records=[]
    (OUT/'inputs').mkdir(); (OUT/'results').mkdir()
    for p,c in pairs:
      tag=f'{p}-{c}';idx=int(np.argmin(abs(stamps*1e-9-times[c])));root=int(stamps[idx]);assert abs(root*1e-9-times[c])<2e-6
      assert root in raw
      original=read_pcd(OLD/f'{tag}-raw-current.pcd');assert np.array_equal(original,raw[root]),tag
      training=[idx-j for j in [0,2,4,6,8,10] if idx>=j and (root-stamps[idx-j])*1e-9<=1.01]
      held=[idx-j for j in [1,3,5,7,9] if idx>=j]
      outside=[idx-j for j in range(11,16) if idx>=j]
      assert not(set(training)&set(held)) and not(set(training)&set(outside))
      inv=np.linalg.inv(odom[root]); groups={}
      for label,indices in [('single',[idx]),('window',training),('heldout',held),('outside',outside)]:
        clouds=[raw[root].copy() if i==idx else transform(raw[int(stamps[i])],inv@odom[int(stamps[i])]) for i in indices]
        for i,a in zip(indices,clouds):
          world_a=transform(a,odom[root]);world_b=transform(raw[int(stamps[i])],odom[int(stamps[i])])
          assert np.max(abs(world_a[:,:3]-world_b[:,:3]))<.0002, 'Frame transform consistency failed'
        a=np.concatenate(clouds);write_pcd(OUT/'inputs'/f'{tag}-{label}-raw.pcd',a)
        groups[label]={'stamps_ns':[int(stamps[i]) for i in indices],'points':len(a),'span_s':[(int(stamps[i])-root)*1e-9 for i in indices]}
      records.append({'previous':p,'current':c,'root_stamp_ns':root,'root_time_match_error_s':float(root*1e-9-times[c]),'groups':groups,
                      'root_world_pose':odom[root].tolist(),'root_exact_raw_equal':True})
    spec.update({'header_counts':header_count,'records':records,'extracted_sha256':{p.name:sha(p) for p in (OUT/'inputs').glob('*.pcd')}})
    (OUT/'manifest.json').write_text(json.dumps(spec,indent=2)+'\n')
    print('EXTRACT_PASS',len(records),'pairs; all root clouds exactly match original archived scans',flush=True)
if __name__=='__main__': main()
